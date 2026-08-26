"""Sequential task state machine similar to CARLA ScenarioRunner behavior trees."""

from __future__ import annotations

from typing import Any

from scenario_runner.behavior_tree import BehaviorContext, NodeStatus, build_mission_tree


class TaskManager:
    def __init__(self, definitions: list[dict[str, Any]], actors: Any, events: Any, metrics: Any) -> None:
        self._events = events
        self._tree = build_mission_tree(definitions)
        self._context = BehaviorContext(actors=actors, events=events, metrics=metrics)
        self._status = NodeStatus.RUNNING

    @property
    def is_complete(self) -> bool:
        return self._status == NodeStatus.SUCCESS

    @property
    def is_failed(self) -> bool:
        return self._status == NodeStatus.FAILURE

    @property
    def active_task_id(self) -> str | None:
        if self._tree._index >= len(self._tree.children):
            return None
        leaf = self._tree.children[self._tree._index]
        return getattr(leaf, "task_id", None)

    @property
    def tree(self) -> Any:
        return self._tree

    def tick(self, sim_time_s: float, dt: float) -> None:
        if self.is_complete:
            return
        self._context.sim_time_s = sim_time_s
        self._status = self._tree.tick(self._context, dt)
