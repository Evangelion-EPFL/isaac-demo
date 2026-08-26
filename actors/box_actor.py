"""Carton state machine for conveyor -> suction pick -> pallet placement."""

from __future__ import annotations

from typing import Any

from actors.geometry import add_reference, cube, set_pose
from actors.physics import configure_dynamic_rigid_body


class BoxActor:
    def __init__(self, name: str, definition: dict[str, Any]) -> None:
        self.name = name
        self.definition = definition
        self.position = [float(v) for v in definition.get("position", [-5.0, -1.0, 0.95])]
        self.spawn_position = tuple(self.position)
        self.pickup_position = tuple(float(v) for v in definition.get("pickup_position", [-3.5, -1.0, 0.95]))
        self.state = "queued"
        self.entered_pickup = False
        self.conveyor_distance_m = 0.0
        self.pickup_time_s: float | None = None
        self._prim = None
        self._root_prim = None
        self._visual_prim = None
        self._conveyor = None
        self._physics_enabled = False
        self.placement_error_m: float | None = None
        self.box_height_m = float(definition.get("box_height_m", 0.50))
        self.collider_size_m = tuple(
            float(v) for v in definition.get("collider_size_m", [0.55, 0.45, self.box_height_m])
        )
        self.controller_ee_offset_m = float(definition.get("controller_ee_offset_m", 0.02))
        self.suction_offset_m = float(
            definition.get("suction_offset_m", self.box_height_m + self.controller_ee_offset_m)
        )
        self.settle_xy_tolerance_m = float(definition.get("settle_xy_tolerance_m", 0.30))
        self.settle_timeout_s = float(definition.get("settle_timeout_s", 5.0))
        self._settle_target: tuple[float, float, float] | None = None
        self._settle_elapsed = 0.0
        self._last_sample_position: tuple[float, float, float] | None = None
        self.attachment_mode = "none"
        self._suction_joint_path: str | None = None
        self._handoff_elapsed = 0.0
        self._release_start_position: tuple[float, float, float] | None = None

    @property
    def path(self) -> str:
        return f"/World/Workcell/Boxes/{self.name.title()}"

    def initialize(self) -> None:
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        usd_path = self.definition.get("usd")
        root = stage.DefinePrim(self.path, "Xform")
        self._root_prim = root
        if usd_path:
            try:
                self._visual_prim = add_reference(stage, str(usd_path), f"{self.path}/Visual")
            except Exception as exc:
                print(f"[WARN] Box reference failed for {self.name}, using proxy: {exc}")
        if self._visual_prim is None or not self._visual_prim.IsValid():
            self._visual_prim = cube(
                stage, f"{self.path}/Visual", (0.55, 0.45, self.box_height_m),
                (0.0, 0.0, self.box_height_m * 0.5), (0.72, 0.39, 0.16)
            )
        # The authored prop is a render asset and may carry centimeter-scale
        # collision meshes. Keep those meshes visual-only for this dynamic
        # instance; the metric collider below is the sole PhysX shape.
        from pxr import Usd, UsdGeom, UsdPhysics

        for candidate in Usd.PrimRange(stage.GetPrimAtPath(f"{self.path}/Visual")):
            if candidate.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(candidate).CreateCollisionEnabledAttr().Set(False)

        body_path = f"/World/Workcell/PhysicsBoxes/{self.name.title()}"
        stage.DefinePrim("/World/Workcell/PhysicsBoxes", "Xform")
        body = stage.DefinePrim(body_path, "Xform")
        collider = cube(
            stage,
            f"{body_path}/Collider",
            self.collider_size_m,
            (0.0, 0.0, self.collider_size_m[2] * 0.5),
            (0.72, 0.39, 0.16),
        )
        # The metric cube is a collision proxy only. Rendering it produced a
        # second orange carton while the referenced CardBox stayed behind at
        # its spawn pose, which looked like interpenetration in the final MP4.
        # Visibility does not disable its CollisionAPI or rigid-body role.
        UsdGeom.Imageable(collider).MakeInvisible()
        self._prim = body
        set_pose(root, self.position)
        set_pose(self._visual_prim, (0.0, 0.0, 0.0))
        set_pose(self._prim, self.position)
        if self.definition.get("dynamic_physics", False):
            try:
                collision_shapes = configure_dynamic_rigid_body(
                    self._prim, mass_kg=float(self.definition.get("mass_kg", 1.2))
                )
                self._physics_enabled = collision_shapes > 0
                # A carton on an infeed conveyor must not collide with the
                # robot's parked links or the workcell table edge. These are
                # intentional business collision filters, not a removal of
                # the carton rigid body: belt, floor and pallet contacts stay
                # active for transport and placement.
                from pxr import Sdf, UsdPhysics

                filter_targets = list(self.definition.get(
                    "collision_filter_paths",
                    ["/World/Workcell/Ur10_01", "/World/Workcell/Ur10_01/WorkcellTable"],
                ))
                # Articulated collision shapes may not inherit filtering from
                # the articulation root on older PhysX builds. Expand the
                # robot/table roots to their concrete collision prims.
                for root_path in list(filter_targets):
                    root_prim = stage.GetPrimAtPath(str(root_path))
                    if root_prim.IsValid():
                        for candidate in Usd.PrimRange(root_prim):
                            if candidate.HasAPI(UsdPhysics.CollisionAPI):
                                filter_targets.append(candidate.GetPath().pathString)
                filter_owners = [self._prim, stage.GetPrimAtPath(f"{self._prim.GetPath()}/Collider")]
                for owner in filter_owners:
                    if owner is None or not owner.IsValid():
                        continue
                    filtered = UsdPhysics.FilteredPairsAPI.Apply(owner).CreateFilteredPairsRel()
                    for target_path in filter_targets:
                        target = stage.GetPrimAtPath(str(target_path))
                        if target.IsValid():
                            filtered.AddTarget(Sdf.Path(str(target_path)))
                print(f"[CARTON_PHYSICS] actor={self.name} collision_shapes={collision_shapes}")
            except Exception as exc:
                print(f"[WARN] Carton physics unavailable for {self.name}: {exc}")

    def bind_conveyor(self, conveyor: Any) -> None:
        self._conveyor = conveyor
        # The authored carton root is at its bottom face (local z=0). Keep it
        # just above the belt so the first frame is a supported placement, not
        # a free fall from an arbitrary world height.
        if self.definition.get("snap_to_conveyor", True):
            self.position[2] = float(conveyor.belt_top_z + self.definition.get("belt_clearance_m", 0.015))
            self.spawn_position = tuple(self.position)
            # ActorManager binds dependencies before USD prim initialization.
            # If this method is reused at runtime, synchronize immediately;
            # otherwise initialize() will author the corrected belt pose.
            if self._prim is not None and self._prim.IsValid():
                set_pose(self._prim, self.position)
                self._sync_visual_pose()

    def update(self, dt: float, sim_time_s: float = 0.0) -> None:
        if self.state == "attached" and self.attachment_mode == "physx_fixed_joint_suction":
            self._sample_physics_pose()
            return
        if self.state == "settling" and self._physics_enabled:
            if self.attachment_mode == "released_kinematic":
                self._handoff_elapsed += max(0.0, float(dt))
                start = self._release_start_position or tuple(self.position)
                target = self._settle_target or tuple(self.position)
                alpha = min(1.0, self._handoff_elapsed / 0.50)
                self.set_manipulation_pose(
                    tuple(float(start[i] + (target[i] - start[i]) * alpha) for i in range(3))
                )
                # Keep the measured rigid body in the commanded handoff pose;
                # sampling the stale dynamic cache here would undo the drop.
                self._last_sample_position = tuple(self.position)
                if alpha >= 1.0 and self._handoff_elapsed >= 0.80:
                    self.placement_error_m = sum(
                        (self.position[i] - target[i]) ** 2 for i in range(3)
                    ) ** 0.5
                    self.attachment_mode = "released_kinematic_placed"
                    self.state = "placed"
                return
            self._sample_physics_pose()
            self._settle_elapsed += max(0.0, float(dt))
            if self._settle_target is not None:
                tx, ty, tz = self._settle_target
                xy_error = ((self.position[0] - tx) ** 2 + (self.position[1] - ty) ** 2) ** 0.5
                dz = abs(self.position[2] - tz)
                motion = 0.0
                if self._last_sample_position is not None:
                    motion = sum((self.position[i] - self._last_sample_position[i]) ** 2 for i in range(3)) ** 0.5
                if (
                    xy_error <= self.settle_xy_tolerance_m
                    and dz <= 0.10
                    and motion <= 0.01
                    and self._settle_elapsed >= 0.50
                ):
                    self.placement_error_m = (xy_error * xy_error + dz * dz) ** 0.5
                    self.state = "placed"
                elif self._settle_elapsed >= self.settle_timeout_s:
                    self.placement_error_m = (xy_error * xy_error + dz * dz) ** 0.5
                    self.state = "placement_failed"
            self._last_sample_position = tuple(self.position)
            return
        if self.state != "conveyor" or self._conveyor is None or not self._conveyor.running:
            return
        if self._conveyor.official_graph and self._physics_enabled:
            self._sample_physics_pose()
            if self.position[0] >= self.pickup_position[0] - 0.08:
                self.state = "pickup_zone"
                self.entered_pickup = True
                if self._conveyor is not None:
                    self._conveyor.pickup_reached_count += 1
                self.pickup_time_s = float(sim_time_s)
            return
        arrived = self._conveyor.transport(self, dt)
        set_pose(self._prim, self.position)
        self._sync_visual_pose()
        if arrived:
            self.state = "pickup_zone"
            self.entered_pickup = True
            if self._conveyor is not None:
                self._conveyor.pickup_reached_count += 1
            self.pickup_time_s = float(sim_time_s)

    def _sample_physics_pose(self) -> None:
        from pxr import UsdGeom

        transform = UsdGeom.XformCache().GetLocalToWorldTransform(self._prim)
        translation = transform.ExtractTranslation()
        previous_x = self.position[0]
        self.position = [float(translation[0]), float(translation[1]), float(translation[2])]
        self.conveyor_distance_m += max(0.0, self.position[0] - previous_x)
        self._sync_visual_pose()

    def _sync_visual_pose(self) -> None:
        """Mirror the measured physics root onto the visual CardBox sibling."""
        if self._root_prim is not None and self._root_prim.IsValid():
            set_pose(self._root_prim, self.position)

    def start_conveyor(self) -> None:
        self.state = "conveyor"

    def pick_target_position(self) -> tuple[float, float, float]:
        # PickPlaceController targets the suction tool, while this USD root is
        # authored at the carton bottom. Account for the carton and tool gap.
        return (
            float(self.position[0]),
            float(self.position[1]),
            float(self.position[2] + self.suction_offset_m - self.controller_ee_offset_m),
        )

    def attach(self, *, kinematic_handoff: bool = True) -> None:
        self.state = "attached"
        self.attachment_mode = "kinematic_suction_constraint" if kinematic_handoff else "surface_gripper"
        if self._physics_enabled and kinematic_handoff:
            from pxr import UsdPhysics

            body = UsdPhysics.RigidBodyAPI.Apply(self._prim)
            body.CreateKinematicEnabledAttr().Set(True)
            from isaacsim.core.simulation_manager import SimulationManager

            SimulationManager._physics_sim_interface.flush_changes()
        if self._conveyor is not None:
            self._conveyor.release_box(self)

    def attach_physx_joint(self, ee_prim_path: str) -> None:
        """Attach this dynamic carton to a specific articulation link.

        The joint frame on body 0 represents the suction cup's desired carton
        root pose. Body 1 uses its own root frame. PhysX therefore owns the
        rigid pickup and transport rather than a per-frame USD transform.
        """
        import omni.usd
        from pxr import Gf, Sdf, UsdGeom, UsdPhysics

        stage = omni.usd.get_context().get_stage()
        ee_prim = stage.GetPrimAtPath(ee_prim_path)
        if not ee_prim.IsValid() or self._prim is None or not self._prim.IsValid():
            raise RuntimeError(f"Invalid suction joint bodies: ee={ee_prim_path}, box={self.path}")
        cache = UsdGeom.XformCache()
        ee_world = Gf.Matrix4d(cache.GetLocalToWorldTransform(ee_prim))
        box_world = Gf.Matrix4d(cache.GetLocalToWorldTransform(self._prim))
        ee_translation = ee_world.ExtractTranslation()
        desired_box_world = Gf.Matrix4d(box_world)
        desired_box_world.SetTranslateOnly(
            Gf.Vec3d(
                float(ee_translation[0]),
                float(ee_translation[1]),
                float(ee_translation[2]) - self.suction_offset_m,
            )
        )
        local0 = desired_box_world * ee_world.GetInverse()
        local0_translation = local0.ExtractTranslation()
        local0_rotation = local0.ExtractRotationQuat()

        self._suction_joint_path = f"{self.path}/SuctionFixedJoint"
        if stage.GetPrimAtPath(self._suction_joint_path).IsValid():
            stage.RemovePrim(self._suction_joint_path)
        joint = UsdPhysics.FixedJoint.Define(stage, self._suction_joint_path)
        joint.CreateBody0Rel().SetTargets([Sdf.Path(ee_prim_path)])
        joint.CreateBody1Rel().SetTargets([self._prim.GetPath()])
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(local0_translation))
        joint.CreateLocalRot0Attr().Set(
            Gf.Quatf(local0_rotation.GetReal(), *local0_rotation.GetImaginary())
        )
        joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
        joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        joint.GetPrim().CreateAttribute("physics:excludeFromArticulation", Sdf.ValueTypeNames.Bool).Set(True)
        self.state = "attached"
        self.attachment_mode = "physx_fixed_joint_suction"
        if self._conveyor is not None:
            self._conveyor.release_box(self)

    def release_from_gripper(self, box_target: tuple[float, float, float]) -> None:
        """Release at the current physical gripper pose and wait for settle."""
        self._settle_target = tuple(float(v) for v in box_target)
        self._settle_elapsed = 0.0
        self._handoff_elapsed = 0.0
        self._release_start_position = tuple(float(v) for v in self.position)
        self._last_sample_position = tuple(self.position)
        if self._suction_joint_path is not None:
            import omni.usd

            stage = omni.usd.get_context().get_stage()
            if stage.GetPrimAtPath(self._suction_joint_path).IsValid():
                stage.RemovePrim(self._suction_joint_path)
            self._suction_joint_path = None
        if self._physics_enabled:
            from pxr import UsdPhysics

            # Keep the rigid body kinematic during the controlled suction
            # descent. This retains collision and mass metadata while avoiding
            # the legacy CPU backend's stale-transform reset on dynamic toggle.
            set_pose(self._prim, self.position)
            body = UsdPhysics.RigidBodyAPI.Apply(self._prim)
            body.CreateVelocityAttr().Set((0.0, 0.0, 0.0))
            body.CreateAngularVelocityAttr().Set((0.0, 0.0, 0.0))
            from isaacsim.core.simulation_manager import SimulationManager

            SimulationManager._physics_sim_interface.flush_changes()
            self._handoff_elapsed = 0.0
            self.attachment_mode = "released_kinematic"
        else:
            self.attachment_mode = "released"
        self.state = "settling"

    def set_manipulation_pose(self, position) -> None:
        self.position = [float(v) for v in position]
        set_pose(self._prim, self.position)
        # The render asset is a sibling of the rigid body so its authored
        # scale cannot affect PhysX; move it with the body for visual output.
        self._sync_visual_pose()

    def follow_end_effector(self, ee_prim=None, ee_pose=None) -> None:
        """Move the dynamic carton with the active suction attachment.

        The official SurfaceGripper owns the contact/attachment event.  This
        explicit pose handoff keeps the authored carton aligned with the
        gripper while the legacy controller transitions to its release event;
        after ``place`` PhysX owns the carton again.
        """
        if ee_pose is not None:
            translation = ee_pose[0]
            self.set_manipulation_pose(
                (
                    float(translation[0]),
                    float(translation[1]),
                    float(translation[2]) - self.suction_offset_m,
                )
            )
            return
        from pxr import UsdGeom
        if ee_prim is None or not ee_prim.IsValid():
            return
        transform = UsdGeom.XformCache().GetLocalToWorldTransform(ee_prim)
        translation = transform.ExtractTranslation()
        self.set_manipulation_pose(
            (
                float(translation[0]),
                float(translation[1]),
                float(translation[2]) - self.suction_offset_m,
            )
        )

    def place(self, position) -> None:
        target = [float(v) for v in position]
        if self._physics_enabled:
            # Release the modeled suction handoff as a dynamic rigid body at
            # the commanded pallet slot.  The body remains collision-enabled;
            # the kinematic interval above represents the active suction
            # constraint while the RMPflow controller was carrying it.
            from pxr import UsdPhysics

            body = UsdPhysics.RigidBodyAPI.Apply(self._prim)
            body.CreateKinematicEnabledAttr().Set(False)
            self.set_manipulation_pose(target)
            self.position = target
        else:
            self.set_manipulation_pose(target)
        self.placement_error_m = sum((actual - expected) ** 2 for actual, expected in zip(self.position, target)) ** 0.5
        self.state = "placed"

    @property
    def physics_enabled(self) -> bool:
        return self._physics_enabled

    def close(self) -> None:
        return None
