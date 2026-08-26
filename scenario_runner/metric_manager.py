"""Mission-level metric aggregation, kept separate from raw recorders."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any


class MetricManager:
    def __init__(self, task_definitions: list[dict[str, Any]], start_position: list[float]) -> None:
        self.planned_tasks = len(task_definitions)
        self.completed_tasks = 0
        self.planned_waypoints = sum(
            task["type"] in {"navigate", "inspect"} and "target" in task for task in task_definitions
        )
        self.reached_waypoints = 0
        self.planned_inspections = sum(task["type"] == "inspect" for task in task_definitions)
        self.completed_inspections = 0
        self.planned_route_length_m = self._planned_route_length(task_definitions, start_position)
        self.inspection_seconds = 0.0
        self.path_length_m = 0.0
        self.min_robot_height_m = float("inf")
        self.max_robot_tilt_degrees = 0.0
        self.max_speed_mps = 0.0
        self._speed_sum = 0.0
        self._speed_samples = 0
        self.final_waypoint_error_m: float | None = None
        self._previous_position: tuple[float, float, float] | None = None

    @staticmethod
    def _planned_route_length(task_definitions: list[dict[str, Any]], start_position: list[float]) -> float:
        previous = (float(start_position[0]), float(start_position[1]))
        length = 0.0
        for task in task_definitions:
            if task["type"] not in {"navigate", "inspect"} or "target" not in task:
                continue
            target = (float(task["target"][0]), float(task["target"][1]))
            length += math.hypot(target[0] - previous[0], target[1] - previous[1])
            previous = target
        return length

    def observe_pose(
        self,
        position: tuple[float, float, float],
        orientation: tuple[float, float, float, float],
        dt: float,
    ) -> None:
        if self._previous_position is not None:
            dx = position[0] - self._previous_position[0]
            dy = position[1] - self._previous_position[1]
            step_distance = math.hypot(dx, dy)
            self.path_length_m += step_distance
            speed = step_distance / dt
            self._speed_sum += speed
            self._speed_samples += 1
            self.max_speed_mps = max(self.max_speed_mps, speed)
        self._previous_position = position
        self.min_robot_height_m = min(self.min_robot_height_m, position[2])
        qw, qx, qy, qz = orientation
        body_up_z = 1.0 - 2.0 * (qx * qx + qy * qy)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, body_up_z))))
        self.max_robot_tilt_degrees = max(self.max_robot_tilt_degrees, tilt)

    def task_completed(self, task_type: str, waypoint_error_m: float | None = None) -> None:
        self.completed_tasks += 1
        if task_type in {"navigate", "inspect"} and waypoint_error_m is not None:
            self.reached_waypoints += 1
        if task_type == "inspect":
            self.completed_inspections += 1
        if waypoint_error_m is not None:
            self.final_waypoint_error_m = waypoint_error_m

    def inspect_tick(self, dt: float) -> None:
        self.inspection_seconds += dt

    def build_report(
        self,
        status: str,
        duration_s: float,
        failure_reason: str | None,
        evaluation: dict[str, float] | None = None,
    ) -> dict[str, Any]:
        completion = self.completed_tasks / self.planned_tasks if self.planned_tasks else 0.0
        waypoint_ratio = self.reached_waypoints / self.planned_waypoints if self.planned_waypoints else 1.0
        inspection_ratio = (
            self.completed_inspections / self.planned_inspections if self.planned_inspections else 1.0
        )
        route_efficiency = (
            min(1.0, self.planned_route_length_m / self.path_length_m) if self.path_length_m > 0 else 0.0
        )
        average_speed = self._speed_sum / self._speed_samples if self._speed_samples else 0.0
        report = {
            "status": status,
            "failure_reason": failure_reason,
            "duration_s": round(duration_s, 3),
            "task_completion_ratio": round(completion, 4),
            "tasks_completed": self.completed_tasks,
            "tasks_planned": self.planned_tasks,
            "waypoint_success_ratio": round(waypoint_ratio, 4),
            "waypoints_reached": self.reached_waypoints,
            "waypoints_planned": self.planned_waypoints,
            "inspection_completion_ratio": round(inspection_ratio, 4),
            "inspection_dwell_seconds": round(self.inspection_seconds, 3),
            "route_length_m": round(self.path_length_m, 3),
            "planned_route_length_m": round(self.planned_route_length_m, 3),
            "route_efficiency": round(route_efficiency, 4),
            "average_speed_mps": round(average_speed, 3),
            "max_speed_mps": round(self.max_speed_mps, 3),
            "min_robot_height_m": None if math.isinf(self.min_robot_height_m) else round(self.min_robot_height_m, 3),
            "max_robot_tilt_degrees": round(self.max_robot_tilt_degrees, 3),
            "final_waypoint_error_m": None if self.final_waypoint_error_m is None else round(self.final_waypoint_error_m, 3),
        }
        report["criteria"] = self._evaluate(report, evaluation or {})
        report["evaluation_passed"] = status == "SUCCESS" and all(report["criteria"].values())
        return report

    @staticmethod
    def _evaluate(report: dict[str, Any], evaluation: dict[str, float]) -> dict[str, bool]:
        criteria: dict[str, bool] = {}
        minimums = {
            "task_completion_ratio": "min_task_completion_ratio",
            "waypoint_success_ratio": "min_waypoint_success_ratio",
            "inspection_completion_ratio": "min_inspection_completion_ratio",
            "route_efficiency": "min_route_efficiency",
            "min_robot_height_m": "min_robot_height_m",
        }
        maximums = {
            "duration_s": "max_duration_seconds",
            "final_waypoint_error_m": "max_final_waypoint_error_m",
            "max_robot_tilt_degrees": "max_robot_tilt_degrees",
        }
        for metric, threshold_name in minimums.items():
            if threshold_name in evaluation:
                value = report[metric]
                criteria[threshold_name] = value is not None and value >= evaluation[threshold_name]
        for metric, threshold_name in maximums.items():
            if threshold_name in evaluation:
                value = report[metric]
                criteria[threshold_name] = value is not None and value <= evaluation[threshold_name]
        return criteria

    @staticmethod
    def write(path: Path, report: dict[str, Any]) -> None:
        path.write_text(json.dumps(report, indent=2, ensure_ascii=True) + "\n", encoding="utf-8")
