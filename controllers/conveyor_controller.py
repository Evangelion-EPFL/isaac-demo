"""Deterministic industrial conveyor drive.

The NVIDIA conveyor extension remains an optional implementation detail.  The
business scenario needs a controller that is observable even when that graph
is not mounted: cartons enter at the infeed, travel only while the motor is
running, stop in the pickup zone, and are explicitly handed to the gripper.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class ConveyorDriveState:
    running: bool = False
    speed_mps: float = 0.0
    belt_distance_m: float = 0.0
    cartons_delivered: int = 0


class ConveyorController:
    def __init__(self, speed_mps: float) -> None:
        self.state = ConveyorDriveState(speed_mps=float(speed_mps))

    def start(self) -> None:
        self.state.running = True

    def stop(self) -> None:
        self.state.running = False

    def set_speed(self, meters_per_second: float) -> None:
        if meters_per_second < 0.0:
            raise ValueError("Conveyor speed must be non-negative")
        self.state.speed_mps = float(meters_per_second)

    def advance(self, dt: float) -> float:
        """Advance the motor and return belt travel for this simulation tick."""
        if not self.state.running:
            return 0.0
        travel = self.state.speed_mps * max(0.0, float(dt))
        self.state.belt_distance_m += travel
        return travel

    def deliver_carton(self) -> None:
        self.state.cartons_delivered += 1
