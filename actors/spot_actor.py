"""Spot actor backed by NVIDIA's pre-trained flat-terrain locomotion policy."""

from __future__ import annotations

from typing import Any

from controllers.spot_policy_controller import SpotPolicyController
from controllers.waypoint_controller import WaypointController


class SpotActor:
    def __init__(self, name: str, definition: dict[str, Any], device: str) -> None:
        self.name = name
        spawn = definition["spawn"]
        self.policy_controller = SpotPolicyController(
            prim_path=f"/World/{name.title()}",
            position=tuple(float(value) for value in spawn["position"]),
            device=device,
        )
        self._add_semantic_label()
        controller = definition.get("controller", {})
        self.waypoint_controller = WaypointController(
            pose_provider=self.pose,
            command_sink=self.policy_controller.set_command,
            max_forward_speed_mps=float(controller.get("max_forward_speed_mps", 0.75)),
            max_lateral_speed_mps=float(controller.get("max_lateral_speed_mps", 0.35)),
            max_yaw_rate_rps=float(controller.get("max_yaw_rate_rps", 0.75)),
        )

    def initialize(self) -> None:
        self.policy_controller.initialize()

    def _add_semantic_label(self) -> None:
        import omni.usd
        from isaacsim.core.experimental.utils.semantics import add_labels

        prim = omni.usd.get_context().get_stage().GetPrimAtPath(f"/World/{self.name.title()}")
        if prim.IsValid():
            add_labels(prim, labels=["spot"], taxonomy="class")

    def pose(self) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
        return self.policy_controller.pose()

    def position(self) -> tuple[float, float, float]:
        return self.pose()[0]

    def update_navigation(self) -> None:
        self.policy_controller.activate()
        self.waypoint_controller.update()

    def stop(self) -> None:
        self.policy_controller.stop()

    def close(self) -> None:
        self.stop()
