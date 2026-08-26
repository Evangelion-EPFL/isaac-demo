from __future__ import annotations

from tasks.base_task import BaseTask


class InspectTask(BaseTask):
    task_type = "inspect"

    def on_enter(self) -> None:
        self._elapsed_s = 0.0
        self.actor = self.actors.get(self.definition["actor"])
        target = self.definition.get("target")
        if target is not None:
            self.actor.waypoint_controller.set_target(
                tuple(float(value) for value in target),
                float(self.definition.get("tolerance_m", 0.5)),
            )
        else:
            self.actor.stop()

    def tick(self, dt: float) -> None:
        if self.definition.get("target") is not None:
            if not self.actor.waypoint_controller.reached_target:
                self.actor.update_navigation()
                return
        self.actor.stop()
        self._elapsed_s += dt
        self.metrics.inspect_tick(dt)

    def is_success(self) -> bool:
        reached = self.definition.get("target") is None or self.actor.waypoint_controller.reached_target
        return reached and self._elapsed_s >= float(self.definition["duration_seconds"])

    def on_exit(self) -> dict[str, float | str]:
        self.actor.stop()
        waypoint_error = None
        if self.definition.get("target") is not None:
            waypoint_error = self.actor.waypoint_controller.distance_to_target
        return {
            "zone": self.definition.get("business_zone", "unspecified"),
            "inspection_seconds": round(self._elapsed_s, 3),
            "waypoint_error_m": waypoint_error,
        }
