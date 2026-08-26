"""Convert world-frame waypoint error into Spot body-frame velocity commands."""

from __future__ import annotations

from math import atan2, cos, hypot, sin
from typing import Callable


class WaypointController:
    def __init__(
        self,
        pose_provider: Callable[[], tuple[tuple[float, float, float], tuple[float, float, float, float]]],
        command_sink: Callable[[float, float, float], None],
        max_forward_speed_mps: float,
        max_lateral_speed_mps: float,
        max_yaw_rate_rps: float,
    ) -> None:
        self._pose_provider = pose_provider
        self._command_sink = command_sink
        self._max_forward = max_forward_speed_mps
        self._max_lateral = max_lateral_speed_mps
        self._max_yaw = max_yaw_rate_rps
        self._target: tuple[float, float] | None = None
        self._tolerance_m = 0.5
        self.distance_to_target = float("inf")
        self.reached_target = False

    def set_target(self, target: tuple[float, float], tolerance_m: float) -> None:
        self._target = target
        self._tolerance_m = tolerance_m
        self.reached_target = False
        self.distance_to_target = float("inf")

    def update(self) -> None:
        if self._target is None:
            raise RuntimeError("WaypointController.update called without a target.")
        (x, y, _), (qw, qx, qy, qz) = self._pose_provider()
        dx, dy = self._target[0] - x, self._target[1] - y
        self.distance_to_target = hypot(dx, dy)
        if self.distance_to_target <= self._tolerance_m:
            self.reached_target = True
            self._command_sink(0.0, 0.0, 0.0)
            return

        # Isaac world poses use scalar-first quaternions: (w, x, y, z).
        yaw = atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        forward_error = cos(yaw) * dx + sin(yaw) * dy
        lateral_error = -sin(yaw) * dx + cos(yaw) * dy
        heading_error = atan2(lateral_error, forward_error)
        vx = self._clamp(0.55 * forward_error, self._max_forward)
        vy = self._clamp(0.55 * lateral_error, self._max_lateral)
        yaw_rate = self._clamp(1.25 * heading_error, self._max_yaw)
        self._command_sink(vx, vy, yaw_rate)

    @staticmethod
    def _clamp(value: float, limit: float) -> float:
        return max(-limit, min(limit, value))
