"""Shared lifecycle contract for declarative scenario tasks."""

from __future__ import annotations

from typing import Any


class BaseTask:
    task_type = "base"

    def __init__(self, definition: dict[str, Any], actors: Any, metrics: Any, events: Any = None) -> None:
        self.definition = definition
        self.actors = actors
        self.metrics = metrics
        self.events = events
        self.task_id = definition["id"]

    def on_enter(self) -> None:
        pass

    def tick(self, dt: float) -> None:
        raise NotImplementedError

    def is_success(self) -> bool:
        raise NotImplementedError

    def on_exit(self) -> dict[str, Any]:
        return {}
