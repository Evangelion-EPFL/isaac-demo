"""Business conveyor actor with an optional NVIDIA conveyor graph adapter."""

from __future__ import annotations

from typing import Any

from actors.geometry import cube, cylinder, set_rotation
from actors.physics import configure_kinematic_rigid_body
from controllers.conveyor_controller import ConveyorController


class ConveyorActor:
    def __init__(self, name: str, definition: dict[str, Any]) -> None:
        self.name = name
        self.definition = definition
        self.position = tuple(float(v) for v in definition.get("position", [-4.0, -1.0, 0.7]))
        self.length = float(definition.get("length_m", 3.0))
        self.width = float(definition.get("width_m", 1.2))
        self.speed_mps = float(definition.get("speed_mps", 0.35))
        self.controller = ConveyorController(self.speed_mps)
        self.official_graph = False
        self._prim = None
        self._rollers = []
        self._phase = 0.0
        self._conveyor_node = None
        self._graph_velocity_attr = None
        self.handoff_count = 0
        self.pickup_reached_count = 0
        self.last_handoff: dict[str, Any] | None = None
        self.belt_top_z = self.position[2] - 0.18 + 0.06
        configured_zone = definition.get("pickup_zone")
        self.pickup_zone = tuple(float(v) for v in configured_zone) if configured_zone else (
            self.position[0] + self.length * 0.43,
            self.position[1],
            self.position[2] + 0.20,
        )

    @property
    def running(self) -> bool:
        return self.controller.state.running

    @property
    def path(self) -> str:
        return f"/World/Workcell/{self.name.title()}"

    def initialize(self) -> None:
        import omni.usd
        from pxr import Gf, UsdGeom

        stage = omni.usd.get_context().get_stage()
        x, y, z = self.position
        cube(stage, f"{self.path}/Frame", (self.length, self.width, 0.25), (x, y, z - 0.35), (0.12, 0.15, 0.19))
        belt = cube(stage, f"{self.path}/Belt", (self.length * 0.92, self.width * 0.82, 0.12), (x, y, z - 0.18), (0.05, 0.20, 0.24))
        # Static guides make the transport route visible and prevent a
        # dynamic carton from drifting sideways before the pickup zone.
        # Keep the guides below the carton midline. Taller walls intersect the
        # authored carton collision hull and can stall the PhysX surface belt.
        rail_height = 0.10
        rail_z = self.belt_top_z + rail_height * 0.5
        rail_thickness = 0.08
        for side in (-1.0, 1.0):
            cube(
                stage,
                f"{self.path}/SideGuide_{'L' if side < 0 else 'R'}",
                (self.length * 0.96, rail_thickness, rail_height),
                (x, y + side * (self.width * 0.47), rail_z),
                (0.16, 0.18, 0.20),
            )
        cube(
            stage,
            f"{self.path}/PickupStop",
            (0.10, self.width * 0.82, 0.32),
            # The authored carton is 0.70 m long along X. Place the stop one
            # half-carton plus half-stop beyond the desired carton center.
            (self.pickup_zone[0] + 0.40, y, self.belt_top_z + 0.05),
            (0.18, 0.20, 0.22),
        )
        for index in range(6):
            roller_x = x - self.length * 0.42 + index * self.length * 0.168
            # The rollers remain static collision assets, but are recessed
            # below the belt's top face. Previously their collision shapes
            # penetrated the belt and ejected a dynamic carton sideways.
            mount = UsdGeom.Xform.Define(stage, f"{self.path}/RollerMount_{index}")
            mount_xform = UsdGeom.XformCommonAPI(mount)
            mount_xform.SetTranslate(Gf.Vec3d(roller_x, y, z - 0.28))
            # A USD cylinder's authored axle is local Z. Rotate the mount once
            # so that axle becomes world Y; the child then spins about local Z.
            mount_xform.SetRotate(Gf.Vec3f(90.0, 0.0, 0.0), UsdGeom.XformCommonAPI.RotationOrderXYZ)
            roller = cylinder(
                stage,
                f"{self.path}/RollerMount_{index}/Roller",
                0.10,
                self.width * 0.92,
                (0.0, 0.0, 0.0),
                (0.32, 0.35, 0.38),
            )
            self._rollers.append(roller)
        self._prim = belt
        if self.definition.get("use_official_graph", False):
            try:
                from isaacsim.asset.gen.conveyor.impl.conveyor import create_conveyor_belt
                from pxr import Gf

                configure_kinematic_rigid_body(belt)
                self._conveyor_node = create_conveyor_belt(stage, belt, prim_name=f"{self.name.title()}Graph")
                self._conveyor_node.GetAttribute("inputs:direction").Set(Gf.Vec3f(1.0, 0.0, 0.0))
                self._graph_velocity_attr = self._conveyor_node.GetParent().GetAttribute("graph:variable:Velocity")
                self._graph_velocity_attr.Set(0.0)
                self.official_graph = True
            except Exception as exc:
                print(f"[WARN] Conveyor graph unavailable; using deterministic belt motion: {exc}")

    def start(self) -> None:
        self.controller.start()
        if self._graph_velocity_attr is not None:
            self._graph_velocity_attr.Set(self.controller.state.speed_mps)

    def stop(self) -> None:
        self.controller.stop()
        if self._graph_velocity_attr is not None:
            self._graph_velocity_attr.Set(0.0)

    def set_speed(self, meters_per_second: float) -> None:
        self.controller.set_speed(meters_per_second)
        self.speed_mps = self.controller.state.speed_mps
        if self.running and self._graph_velocity_attr is not None:
            self._graph_velocity_attr.Set(self.speed_mps)

    def release_box(self, box) -> None:
        """Record handoff from conveyor transport to the manipulator."""
        if not getattr(box, "entered_pickup", False):
            raise RuntimeError(f"Conveyor handoff before pickup zone: box={box.name}")
        box.state = "attached"
        self.controller.deliver_carton()
        self.handoff_count += 1
        self.last_handoff = {
            "box": box.name,
            "position": [round(float(v), 4) for v in box.position],
            "travel_m": round(float(box.conveyor_distance_m), 4),
            "mode": "official_graph" if self.official_graph else "deterministic_drive",
        }

    def update(self, dt: float, sim_time_s: float = 0.0) -> None:
        # Visible roller motion is part of the deterministic actuator model.
        # The belt axis is X and each roller axle is Y. Rotate the cylinder
        # around that axle; do not change the axle direction every frame.
        import math

        travel = self.controller.advance(dt)
        if travel <= 0.0:
            return
        self._phase = (self._phase + travel / 0.14) % (2.0 * math.pi)
        angle = math.degrees(self._phase)
        for roller in self._rollers:
            set_rotation(roller, (0.0, 0.0, angle))

    def transport(self, box, dt: float) -> bool:
        if self.official_graph:
            return False
        travel = self.controller.state.speed_mps * max(0.0, float(dt)) if self.running else 0.0
        if travel <= 0.0:
            return False
        target_x = self.pickup_zone[0]
        previous_x = box.position[0]
        box.position[0] = min(target_x, previous_x + travel)
        box.conveyor_distance_m += box.position[0] - previous_x
        return box.position[0] >= target_x - 1e-3

    def close(self) -> None:
        self.stop()
