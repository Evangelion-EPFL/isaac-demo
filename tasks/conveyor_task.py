from __future__ import annotations

from tasks.base_task import BaseTask


class ConveyorTask(BaseTask):
    task_type = "conveyor"

    def on_enter(self) -> None:
        self.conveyor = self.actors.get(self.definition["actor"])
        self._done = False
        action = self.definition.get("action", "start")
        if action == "start":
            self.conveyor.start()
            if self.events:
                self.events.emit(0.0, "CONVEYOR_STARTED", actor=self.conveyor.name, mode="official_graph" if self.conveyor.official_graph else "kinematic")
            self._done = True
        elif action == "stop":
            self.conveyor.stop()
            self._done = True
        else:
            raise ValueError(f"Unsupported conveyor action: {action}")

    def tick(self, dt: float) -> None:
        return None

    def is_success(self) -> bool:
        return self._done

    def on_exit(self) -> dict:
        return {"actor": self.conveyor.name, "action": self.definition.get("action", "start")}
