"""UR10 workcell actor.

The actor prefers the standard Isaac Sim UR10 + SurfaceGripper adapter. When
the optional robot asset is not mounted, a clearly labelled kinematic visual
fallback still produces a deterministic business demo and records the mode.
"""

from __future__ import annotations

from typing import Any

from actors.geometry import add_reference, cylinder, cube, set_pose
from controllers.ur10_palletizing_controller import UR10PalletizingController


class UR10Actor:
    def __init__(self, name: str, definition: dict[str, Any]) -> None:
        self.name = name
        self.definition = definition
        self.position = tuple(float(v) for v in definition.get("position", [-4.0, 0.75, 0.4]))
        self.controller = UR10PalletizingController(name, definition)
        self.phase = "idle"
        self.phase_elapsed = 0.0
        self.phase_duration = 1.0
        self._box = None
        self._target = None
        self._ee = None
        self.mode = "uninitialized"
        self.require_articulation_controller = bool(definition.get("require_articulation_controller", False))
        self._last_policy_event = -2
        self._articulation_drive_confirmed = False
        self.grasped = False
        self._release_requested = False
        self._carry_gripper_opened = False
        self.grasp_error_m: float | None = None
        self.release_error_m: float | None = None
        self.grasp_mode = "none"
        # Do not accept suction while the tool is still visibly above the box.
        # A loose gate causes the kinematic handoff to snap the carton upward.
        self.grasp_tolerance_m = float(definition.get("grasp_tolerance_m", 0.17))
        self.release_tolerance_m = float(definition.get("release_tolerance_m", 0.30))
        self.require_native_surface_gripper = bool(definition.get("require_native_surface_gripper", False))
        self.contact_search_depth_m = float(definition.get("contact_search_depth_m", 0.12))
        self.cartesian_hold_timeout_s = float(definition.get("cartesian_hold_timeout_s", 30.0))
        self._grasp_hold_elapsed = 0.0
        self.grasp_dwell_seconds = float(definition.get("grasp_dwell_seconds", 0.80))
        self._grasp_dwell_elapsed = 0.0
        self._grasp_box_start_position = None
        self.grasp_dwell_complete = False
        self.motion_phase = "idle"
        self._release_hold_elapsed = 0.0
        self._last_hold_report_second = -1
        # Keep the suction tool above the pallet/workcell collision envelope;
        # the carton is released from this clearance and settles dynamically.
        self.release_clearance_m = float(definition.get("release_clearance_m", 0.25))
        self.transfer_clearance_m = float(definition.get("transfer_clearance_m", 0.45))
        self._box_target = None
        self._release_target = None

    @property
    def path(self) -> str:
        return f"/World/Workcell/{self.name.title()}"

    def initialize(self) -> None:
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        stage.DefinePrim("/World/Workcell", "Xform")
        try:
            self.controller.initialize(stage, self.path, self.position)
            self.mode = self.controller.mode
        except Exception as exc:
            if self.require_articulation_controller:
                raise RuntimeError(f"UR10 articulation controller initialization failed: {exc}") from exc
            print(f"[WARN] UR10 controller initialization failed; using kinematic adapter: {exc}")
            self.mode = "kinematic_fallback"
        if self.require_articulation_controller and self.mode != "isaac_single_manipulator_surface_gripper":
            raise RuntimeError(f"UR10 requires articulation controller, got mode={self.mode}")
        # A small end-effector marker makes the motion readable even when the
        # optional robot USD is absent or has no manipulators extension enabled.
        x, y, z = self.position
        cube(stage, f"{self.path}/WorkcellTable", (2.8, 1.8, 0.35), (x, y, z - 0.2), (0.08, 0.10, 0.12))
        self._ee = cylinder(stage, f"{self.path}/SuctionToolMarker", 0.11, 0.22, (x, y, z + 1.55), (0.18, 0.18, 0.20))
        self._ee_link_prim = stage.GetPrimAtPath(f"{self.path}/ee_link")

    def begin_pick_place(self, box: Any, target: Any, duration: float = 3.0) -> None:
        self._box = box
        requested_target = tuple(float(v) for v in target)
        # The pallet actor supplies the suction tool / end-effector target.
        # BoxActor stores its authored root at the carton bottom, so derive a
        # separate root target instead of treating the EE z as the box z.
        self._box_target = (
            requested_target[0],
            requested_target[1],
            requested_target[2] - float(box.box_height_m),
        )
        self._target = requested_target
        self._release_target = (
            requested_target[0],
            requested_target[1],
            requested_target[2] + self.release_clearance_m,
        )
        self.phase = "approach"
        self.motion_phase = "approach_pick"
        self.phase_elapsed = 0.0
        self.phase_duration = max(0.5, duration / 3.0)
        self.grasped = False
        self._release_requested = False
        self._carry_gripper_opened = False
        self.controller._pick_position = box.pick_target_position()
        self.controller.set_target(self._target)
        self.controller.set_transfer_clearance(self.transfer_clearance_m)
        if self.controller.runtime_ready:
            approach_height = max(self.controller._pick_position[2], self._target[2]) + float(
                self.definition.get("approach_clearance_m", 0.35)
            )
            self.controller.reset_cycle(approach_height)
        self.grasp_error_m = None
        self.release_error_m = None
        self.grasp_mode = "none"
        self._grasp_hold_elapsed = 0.0
        self._grasp_dwell_elapsed = 0.0
        self._grasp_box_start_position = None
        self.grasp_dwell_complete = False
        self._release_hold_elapsed = 0.0
        self._last_hold_report_second = -1

    @property
    def busy(self) -> bool:
        return self.phase not in {"idle", "complete"}

    @property
    def complete(self) -> bool:
        return self.phase == "complete"

    def update(self, dt: float, sim_time_s: float = 0.0) -> None:
        if self.mode == "isaac_single_manipulator_surface_gripper":
            try:
                self.controller.initialize_runtime()
                if not getattr(self, "_runtime_debug_printed", False):
                    print(
                        "[UR10_RUNTIME] "
                        f"ready={self.controller.runtime_ready} "
                        f"event={self.controller.controller_event} "
                        f"pick={self.controller._pick_position} target={self.controller._target}"
                    )
                    self._runtime_debug_printed = True
                if self.busy:
                    if self.phase == "settling":
                        # Continue NVIDIA's phase 8/9 retreat after opening the
                        # gripper. Completing as soon as the carton settled left
                        # the tool parked on top of the delivered box, which made
                        # release ambiguous and weakened the final workcell shot.
                        controller_done = self.controller.step_pick_place()
                        if self._box.state in {"placed", "placement_failed"} and controller_done:
                            self.phase = "complete"
                            self.motion_phase = "complete"
                        return
                    if self.phase == "grasp_dwell":
                        # Keep the suction cup on the carton for a visible
                        # contact interval before allowing the lift event.
                        self.controller.hold_end_effector_target(self.controller._pick_position)
                        self._grasp_dwell_elapsed += max(0.0, float(dt))
                        if self.grasped and self._box.state == "attached":
                            ee_pose = self.controller.robot.end_effector.get_world_pose()
                            translation = ee_pose[0]
                            target_root = (
                                float(translation[0]),
                                float(translation[1]),
                                float(translation[2]) - self._box.suction_offset_m,
                            )
                            start_root = self._grasp_box_start_position or tuple(self._box.position)
                            alpha = min(1.0, self._grasp_dwell_elapsed / max(self.grasp_dwell_seconds, 1e-6))
                            self._box.set_manipulation_pose(
                                tuple(start_root[i] + (target_root[i] - start_root[i]) * alpha for i in range(3))
                            )
                        if self._grasp_dwell_elapsed >= self.grasp_dwell_seconds:
                            self.grasp_dwell_complete = True
                            self.phase = "policy_pick"
                            self.motion_phase = "lift_clearance"
                        return
                    controller_event = self.controller.controller_event
                    # Keep the suction cup closed while RMPflow converges to
                    # the carton surface. The tutorial controller otherwise
                    # advances based only on time and can close in free space.
                    if controller_event == 3 and self._box.state != "attached":
                        self.grasp_error_m = self._cartesian_error(
                            self.controller._pick_position,
                            include_controller_offset=True,
                        )
                        native_closed = False
                        if self.grasp_error_m <= self.grasp_tolerance_m:
                            native_closed = self.controller.try_close_gripper()
                        if self.grasp_error_m > self.grasp_tolerance_m or not native_closed:
                            self._grasp_hold_elapsed += dt
                            search_target = list(self.controller._pick_position)
                            if self.grasp_error_m <= self.grasp_tolerance_m:
                                search_target[2] -= self.contact_search_depth_m
                            self.controller.hold_end_effector_target(search_target)
                            self._report_hold("grasp", self.grasp_error_m, self._grasp_hold_elapsed)
                            if self._grasp_hold_elapsed > self.cartesian_hold_timeout_s:
                                raise RuntimeError(
                                    "UR10 grasp convergence timeout: "
                                    f"error={self.grasp_error_m:.3f} m"
                                )
                            return
                    # Likewise, never execute phase 7 (open gripper) above or
                    # beside the pallet. Hold the Cartesian release target
                    # until the measured pose is within tolerance.
                    if controller_event == 7 and not self._release_requested:
                        self.release_error_m = self._cartesian_error(
                            self._release_target or self._target,
                            include_controller_offset=True,
                        )
                        if self.release_error_m > self.release_tolerance_m:
                            self._release_hold_elapsed += dt
                            self.controller.hold_end_effector_target(self._release_target or self._target)
                            # The release gate intentionally pauses the
                            # tutorial controller's phase transition, but the
                            # selected carton must still follow the moving
                            # suction tool while RMPflow converges.
                            if (
                                self.grasped
                                and self._box.state == "attached"
                                and self._box.attachment_mode == "kinematic_suction_constraint"
                            ):
                                ee_pose = self.controller.robot.end_effector.get_world_pose()
                                self._box.follow_end_effector(ee_pose=ee_pose)
                            self._report_hold("release", self.release_error_m, self._release_hold_elapsed)
                            if self._release_hold_elapsed > self.cartesian_hold_timeout_s:
                                raise RuntimeError(
                                    "UR10 release convergence timeout: "
                                    f"error={self.release_error_m:.3f} m"
                                )
                            return
                    done = self.controller.step_pick_place()
                    if self.controller.controller_event != self._last_policy_event:
                        self._last_policy_event = self.controller.controller_event
                        ee = None
                        try:
                            ee = self.controller.robot.end_effector.get_world_pose()[0]
                            ee = tuple(float(v) for v in ee)
                        except Exception:
                            pass
                        print(
                            f"[UR10_POLICY] event={self._last_policy_event} mode={self.mode} "
                            f"ee={ee} box={tuple(round(float(v), 3) for v in self._box.position)}"
                        )
                    if not self._articulation_drive_confirmed and self.controller.max_joint_delta_rad > 0.03:
                        self._articulation_drive_confirmed = True
                        print(
                            "[UR10_ARTICULATION_DRIVE_ACTIVE] "
                            f"joint_delta_rad={self.controller.max_joint_delta_rad:.4f}"
                        )
                    if self.controller.controller_event >= 4 and self._box.state != "attached":
                        ee_position = self.controller.robot.end_effector.get_world_pose()[0]
                        ee_position = tuple(float(v) for v in ee_position)
                        expected_pick = (
                            self.controller._pick_position[0],
                            self.controller._pick_position[1],
                            self.controller._pick_position[2] + self.controller.end_effector_offset_z_m,
                        )
                        self.grasp_error_m = sum(
                            (ee_position[index] - expected_pick[index]) ** 2 for index in range(3)
                        ) ** 0.5
                        if self.grasp_error_m > self.grasp_tolerance_m:
                            raise RuntimeError(
                                "UR10 gripper did not reach carton surface: "
                                f"error={self.grasp_error_m:.3f} m, tolerance={self.grasp_tolerance_m:.3f} m"
                            )
                        native_grip = self.controller.gripper_closed
                        if self.require_native_surface_gripper and not native_grip:
                            raise RuntimeError("UR10 native SurfaceGripper did not close on carton")
                        # Keep native suction closed through contact and the
                        # initial lift. The kinematic handoff stabilizes the
                        # selected carton during the later place transfer.
                        self._box.attach(kinematic_handoff=True)
                        self._grasp_box_start_position = tuple(self._box.position)
                        self.grasp_mode = self._box.attachment_mode
                        self.grasped = True
                        self.phase = "grasp_dwell"
                        self.motion_phase = "grasp_contact_hold"
                        self._grasp_dwell_elapsed = 0.0
                        return
                    if (
                        self.grasped
                        and self._box.state == "attached"
                        and self._box.attachment_mode == "kinematic_suction_constraint"
                    ):
                        try:
                            ee_pose = self.controller.robot.end_effector.get_world_pose()
                            self._box.follow_end_effector(ee_pose=ee_pose)
                        except Exception:
                            self._box.follow_end_effector(self._ee_link_prim)
                    # The native suction constraint can hold the carton during
                    # the vertical lift, but it also blocks the legacy RMPflow
                    # controller from starting the horizontal place transfer.
                    # Open it after lift-clearance; the explicit kinematic
                    # handoff keeps the carton attached until release.
                    if (
                        self.grasped
                        and self.controller.controller_event >= 6
                        and not self._carry_gripper_opened
                    ):
                        self.controller.open_gripper()
                        self._carry_gripper_opened = True
                        self.motion_phase = "place_transfer"
                    # NVIDIA's phase 7 opens the gripper; phase 8 starts the
                    # retreat. Release exactly at that transition and let the
                    # dynamic carton settle onto the pallet under PhysX.
                    if self.controller.controller_event >= 8 and not self._release_requested:
                        ee_position = None
                        try:
                            ee_position = self.controller.robot.end_effector.get_world_pose()[0]
                            ee_position = tuple(float(v) for v in ee_position)
                        except Exception:
                            pass
                        if ee_position is None:
                            raise RuntimeError("UR10 release requires a readable end-effector pose")
                        expected_release = (
                            (self._release_target or self._target)[0],
                            (self._release_target or self._target)[1],
                            (self._release_target or self._target)[2] + self.controller.end_effector_offset_z_m,
                        )
                        self.release_error_m = sum(
                            (ee_position[i] - expected_release[i]) ** 2 for i in range(3)
                        ) ** 0.5
                        if self.release_error_m > self.release_tolerance_m:
                            raise RuntimeError(
                                "UR10 did not reach release pose: "
                                f"error={self.release_error_m:.3f} m, tolerance={self.release_tolerance_m:.3f} m"
                            )
                        box_target = self._box_target or (
                            self._target[0],
                            self._target[1],
                            self._target[2] - self._box.box_height_m,
                        )
                        self._box.release_from_gripper(box_target)
                        self.controller.open_gripper()
                        self._release_requested = True
                        self.phase = "settling"
                        self.motion_phase = "release_settle"
                    return
            except Exception as exc:
                import traceback

                traceback.print_exc()
                if self.require_articulation_controller:
                    raise RuntimeError(f"UR10 articulation runtime failed: {exc}") from exc
                print(f"[WARN] UR10 runtime controller failed; preserving evidence with adapter: {exc}")
                self.mode = "usd_kinematic_adapter"
        if not self.busy:
            return
        self.phase_elapsed += dt
        ratio = min(1.0, self.phase_elapsed / self.phase_duration)
        bx, by, bz = self.position
        if self.phase == "approach":
            box_pos = self._box.position
            ee_pos = (box_pos[0], box_pos[1], box_pos[2] + 0.38)
            self._move_ee(ee_pos)
            if ratio >= 1.0:
                self._box.attach()
                self.phase = "grasp_dwell"
                self.motion_phase = "grasp_contact_hold"
                self.phase_elapsed = 0.0
        elif self.phase == "grasp_dwell":
            self._move_ee((self._box.position[0], self._box.position[1], self._box.position[2] + self._box.suction_offset_m))
            if self.phase_elapsed >= self.grasp_dwell_seconds:
                self.grasp_dwell_complete = True
                self.phase = "transfer"
                self.motion_phase = "carry"
                self.phase_elapsed = 0.0
        elif self.phase == "transfer":
            box_pos = self._box.position
            tx, ty, tz = self._target
            ee_pos = (box_pos[0] + (tx - box_pos[0]) * ratio, box_pos[1] + (ty - box_pos[1]) * ratio, tz + 0.38)
            self._box.set_manipulation_pose((ee_pos[0], ee_pos[1], ee_pos[2] - 0.38))
            self._move_ee(ee_pos)
            if ratio >= 1.0:
                self.phase = "place"
                self.motion_phase = "place_descend"
                self.phase_elapsed = 0.0
        elif self.phase == "place":
            self._move_ee((self._target[0], self._target[1], self._target[2] + 0.34))
            if ratio >= 1.0:
                self._box.place(self._box_target or self._target)
                self.phase = "complete"
                self.motion_phase = "complete"
                self.phase_elapsed = 0.0

    def _cartesian_error(self, target, *, include_controller_offset: bool) -> float:
        ee_position = self.controller.robot.end_effector.get_world_pose()[0]
        ee_position = tuple(float(v) for v in ee_position)
        expected_z = float(target[2])
        if include_controller_offset:
            expected_z += self.controller.end_effector_offset_z_m
        expected = (float(target[0]), float(target[1]), expected_z)
        return sum((ee_position[index] - expected[index]) ** 2 for index in range(3)) ** 0.5

    def _report_hold(self, boundary: str, error_m: float, elapsed_s: float) -> None:
        second = int(elapsed_s)
        if second != self._last_hold_report_second:
            self._last_hold_report_second = second
            print(
                f"[UR10_CARTESIAN_HOLD] boundary={boundary} "
                f"error_m={error_m:.4f} elapsed_s={elapsed_s:.2f}"
            )

    def _move_ee(self, position) -> None:
        if self._ee is not None:
            set_pose(self._ee, position)
        if self.controller is not None:
            self.controller.set_target(position)

    def close(self) -> None:
        self.controller.close()
