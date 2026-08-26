"""Small behavior-tree runtime used by the warehouse mission.

The tree is deliberately deterministic and inspectable: business tasks are
leaves, while the sequence node controls progression and can be extended with
parallel, selector, or condition nodes without changing robot controllers.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Any

from tasks.inspect_task import InspectTask
from tasks.navigate_task import NavigateTask
from tasks.wait_task import WaitTask
from tasks.conveyor_task import ConveyorTask
from tasks.palletize_task import PalletizeTask
from tasks.wait_event_task import WaitEventTask
from tasks.conveyor_transport_task import ConveyorTransportTask


class NodeStatus(str, Enum):
    RUNNING = "RUNNING"
    SUCCESS = "SUCCESS"
    FAILURE = "FAILURE"


@dataclass
class BehaviorContext:
    actors: Any
    events: Any
    metrics: Any
    sim_time_s: float = 0.0


class BehaviorNode:
    def tick(self, context: BehaviorContext, dt: float) -> NodeStatus:
        raise NotImplementedError

    def reset(self) -> None:
        pass


class SequenceNode(BehaviorNode):
    """Run children in order; one running child owns the current tick."""

    def __init__(self, children: list[BehaviorNode], name: str = "MissionSequence") -> None:
        self.children = children
        self.name = name
        self._index = 0

    def tick(self, context: BehaviorContext, dt: float) -> NodeStatus:
        while self._index < len(self.children):
            status = self.children[self._index].tick(context, dt)
            if status == NodeStatus.RUNNING:
                return status
            if status == NodeStatus.FAILURE:
                return status
            self._index += 1
        return NodeStatus.SUCCESS

    def reset(self) -> None:
        self._index = 0
        for child in self.children:
            child.reset()


class SelectorNode(BehaviorNode):
    """Try children in order until one succeeds; useful for recovery branches."""

    def __init__(self, children: list[BehaviorNode], name: str = "Selector") -> None:
        self.children = children
        self.name = name
        self._index = 0

    def tick(self, context: BehaviorContext, dt: float) -> NodeStatus:
        while self._index < len(self.children):
            status = self.children[self._index].tick(context, dt)
            if status == NodeStatus.RUNNING:
                return status
            if status == NodeStatus.SUCCESS:
                return status
            self._index += 1
        return NodeStatus.FAILURE

    def reset(self) -> None:
        self._index = 0
        for child in self.children:
            child.reset()


class ParallelAllNode(BehaviorNode):
    """Tick all children; succeeds when all succeed and fails on any failure."""

    def __init__(self, children: list[BehaviorNode], name: str = "ParallelAll") -> None:
        self.children = children
        self.name = name
        self._finished: set[int] = set()

    def tick(self, context: BehaviorContext, dt: float) -> NodeStatus:
        any_running = False
        for index, child in enumerate(self.children):
            if index in self._finished:
                continue
            status = child.tick(context, dt)
            if status == NodeStatus.FAILURE:
                return status
            if status == NodeStatus.SUCCESS:
                self._finished.add(index)
            else:
                any_running = True
        return NodeStatus.RUNNING if any_running or len(self._finished) < len(self.children) else NodeStatus.SUCCESS

    def reset(self) -> None:
        self._finished.clear()
        for child in self.children:
            child.reset()


class ConditionNode(BehaviorNode):
    """Leaf for a cheap world/metric predicate used by recovery and guards."""

    def __init__(self, predicate: Any, name: str = "Condition") -> None:
        self.predicate = predicate
        self.name = name

    def tick(self, context: BehaviorContext, dt: float) -> NodeStatus:
        return NodeStatus.SUCCESS if self.predicate(context) else NodeStatus.FAILURE


TASK_TYPES = {
    "wait": WaitTask,
    "navigate": NavigateTask,
    "inspect": InspectTask,
    "conveyor": ConveyorTask,
    "conveyor_transport": ConveyorTransportTask,
    "palletize": PalletizeTask,
    "pick": PalletizeTask,
    "place": PalletizeTask,
    "wait_event": WaitEventTask,
}


class TaskLeaf(BehaviorNode):
    """Adapter from a declarative task to the common task lifecycle contract."""

    def __init__(self, definition: dict[str, Any]) -> None:
        task_type = definition["type"]
        self.definition = definition
        self.task = TASK_TYPES[task_type]
        self.task_id = definition["id"]
        self.task_type = task_type
        self._instance: Any | None = None
        self._entered = False

    def tick(self, context: BehaviorContext, dt: float) -> NodeStatus:
        if not self._entered:
            self._instance = self.task(self.definition, context.actors, context.metrics, context.events)
            self._instance.on_enter()
            self._entered = True
            context.events.emit(
                context.sim_time_s,
                "TASK_STARTED",
                task_id=self.task_id,
                task_type=self.task_type,
                business_zone=self.definition.get("business_zone"),
            )

        self._instance.tick(dt)
        if getattr(self._instance, "is_failure", lambda: False)():
            return NodeStatus.FAILURE
        if not self._instance.is_success():
            return NodeStatus.RUNNING

        detail = self._instance.on_exit()
        context.metrics.task_completed(self.task_type, detail.get("waypoint_error_m"))
        context.events.emit(context.sim_time_s, "TASK_COMPLETED", task_id=self.task_id, **detail)
        return NodeStatus.SUCCESS

    def reset(self) -> None:
        self._instance = None
        self._entered = False


def build_mission_tree(task_definitions: list[dict[str, Any]]) -> SequenceNode:
    return SequenceNode([TaskLeaf(definition) for definition in task_definitions])
