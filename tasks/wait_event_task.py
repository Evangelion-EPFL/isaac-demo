from __future__ import annotations

from tasks.base_task import BaseTask


class WaitEventTask(BaseTask):
    task_type = "wait_event"

    def on_enter(self) -> None:
        self.event_name = str(self.definition["event"])
        self._received = False
        if self.events:
            self._received = any(item.get("event") == self.event_name for item in self.events.events)

    def tick(self, dt: float) -> None:
        if self.events:
            self._received = any(item.get("event") == self.event_name for item in self.events.events)
        if self._received and self.event_name == "PALLETIZED":
            if not any(item.get("event") == "SPOT_DISPATCHED" for item in self.events.events):
                self.events.emit(0.0, "SPOT_DISPATCHED", reason="PALLETIZED event")

    def is_success(self) -> bool:
        return self._received

    def on_exit(self) -> dict:
        return {"waited_for_event": self.event_name}
