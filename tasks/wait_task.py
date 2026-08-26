from __future__ import annotations

from tasks.base_task import BaseTask


class WaitTask(BaseTask):
    task_type = "wait"

    def on_enter(self) -> None:
        self._elapsed_s = 0.0

    def tick(self, dt: float) -> None:
        self._elapsed_s += dt

    def is_success(self) -> bool:
        return self._elapsed_s >= float(self.definition["duration_seconds"])

    def on_exit(self) -> dict[str, float]:
        return {"waited_seconds": round(self._elapsed_s, 3)}
