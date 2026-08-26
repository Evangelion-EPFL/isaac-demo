"""Scenario task for a real carton handoff from infeed to pickup zone."""

from __future__ import annotations

from tasks.base_task import BaseTask


class ConveyorTransportTask(BaseTask):
    task_type = "conveyor_transport"

    def on_enter(self) -> None:
        self.conveyor = self.actors.get(self.definition["actor"])
        self.box = self.actors.get(self.definition["box"])
        self._completed = False
        self._last_progress_second = -1
        self.conveyor.start()
        self.box.start_conveyor()
        if self.events:
            self.events.emit(
                0.0,
                "CONVEYOR_STARTED",
                actor=self.conveyor.name,
                mode="official_graph" if self.conveyor.official_graph else "deterministic_drive",
                speed_mps=self.conveyor.speed_mps,
            )

    def tick(self, dt: float) -> None:
        if self.events:
            second = int(self.events.current_time_s)
            if second != self._last_progress_second:
                self._last_progress_second = second
                self.events.emit(
                    0.0,
                    "CONVEYOR_CARTON_PROGRESS",
                    actor=self.box.name,
                    position=[round(value, 4) for value in self.box.position],
                    travel_m=round(self.box.conveyor_distance_m, 4),
                    physics_enabled=self.box.physics_enabled,
                )
        if not self.box.entered_pickup:
            return
        if self.events:
            self.events.emit(
                0.0,
                "BOX_ENTERED_PICKUP_ZONE",
                actor=self.box.name,
                position=list(self.box.position),
                travel_m=round(self.box.conveyor_distance_m, 4),
                pickup_time_s=round(self.box.pickup_time_s or 0.0, 4),
            )
        self.conveyor.stop()
        self._completed = True

    def is_success(self) -> bool:
        return self._completed

    def on_exit(self) -> dict:
        return {
            "box": self.box.name,
            "box_position": [round(value, 4) for value in self.box.position],
            "transport_m": round(self.box.conveyor_distance_m, 4),
            "physics_enabled": self.box.physics_enabled,
            "official_graph": self.conveyor.official_graph,
        }
