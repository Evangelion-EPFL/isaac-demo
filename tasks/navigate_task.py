from __future__ import annotations

from tasks.base_task import BaseTask


class NavigateTask(BaseTask):
    task_type = "navigate"

    def on_enter(self) -> None:
        self.actor = self.actors.get(self.definition["actor"])
        self.actor.waypoint_controller.set_target(
            tuple(float(value) for value in self.definition["target"]),
            float(self.definition.get("tolerance_m", 0.5)),
        )

    def tick(self, dt: float) -> None:
        self.actor.update_navigation()

    def is_success(self) -> bool:
        return self.actor.waypoint_controller.reached_target

    def on_exit(self) -> dict[str, float | str]:
        self.actor.stop()
        return {
            "zone": self.definition.get("business_zone", "unspecified"),
            "waypoint_error_m": self.actor.waypoint_controller.distance_to_target,
        }
