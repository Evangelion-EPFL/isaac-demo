"""Global failure criteria evaluated at the task cadence."""

from __future__ import annotations

import math
from typing import Any


class ConditionManager:
    def __init__(self, definitions: list[dict[str, Any]], actor_manager: Any) -> None:
        self._definitions = definitions
        self._actors = actor_manager

    def failure_reason(self, sim_time_s: float) -> str | None:
        for definition in self._definitions:
            condition_type = definition["type"]
            if condition_type == "timeout" and sim_time_s >= float(definition["seconds"]):
                return f"timeout after {definition['seconds']} seconds"
            if condition_type == "robot_fallen":
                actor = self._actors.get(definition["actor"])
                position, orientation = actor.pose()
                if position[2] < float(definition["min_height_m"]):
                    return f"{definition['actor']} fell below {definition['min_height_m']} m"
                qw, qx, qy, qz = orientation
                body_up_z = 1.0 - 2.0 * (qx * qx + qy * qy)
                tilt_degrees = math.degrees(math.acos(max(-1.0, min(1.0, body_up_z))))
                max_tilt = float(definition.get("max_tilt_degrees", 60.0))
                if tilt_degrees > max_tilt:
                    return f"{definition['actor']} exceeded {max_tilt} degree tilt"
            if condition_type not in {"timeout", "robot_fallen"}:
                raise ValueError(f"Unsupported failure condition: {condition_type}")
        return None
