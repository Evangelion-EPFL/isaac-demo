"""Actor construction boundary between YAML definitions and Isaac actors."""

from __future__ import annotations

from typing import Any

from actors.spot_actor import SpotActor
from actors.conveyor_actor import ConveyorActor
from actors.ur10_actor import UR10Actor
from actors.pallet_actor import PalletActor
from actors.box_actor import BoxActor


class ActorManager:
    def __init__(self, definitions: dict[str, Any], device: str, spot_device: str | None = None) -> None:
        self._definitions = definitions
        self._device = device
        self._spot_device = spot_device or device
        self.actors: dict[str, Any] = {}

    def spawn_all(self) -> None:
        for name, definition in self._definitions.items():
            actor_type = definition.get("type")
            if actor_type == "spot":
                self.actors[name] = SpotActor(name, definition, self._spot_device)
            elif actor_type == "conveyor":
                self.actors[name] = ConveyorActor(name, definition)
            elif actor_type == "ur10":
                self.actors[name] = UR10Actor(name, definition)
            elif actor_type == "pallet":
                self.actors[name] = PalletActor(name, definition)
            elif actor_type == "box":
                self.actors[name] = BoxActor(name, definition)
            else:
                raise ValueError(f"Unknown actor type for '{name}': {actor_type}")
        conveyor = next((actor for actor in self.actors.values() if isinstance(actor, ConveyorActor)), None)
        if conveyor is not None:
            for actor in self.actors.values():
                if isinstance(actor, BoxActor):
                    actor.bind_conveyor(conveyor)

    def get(self, name: str) -> Any:
        return self.actors[name]

    def initialize(self) -> None:
        for actor in self.actors.values():
            actor.initialize()

    def update(self, dt: float, sim_time_s: float = 0.0) -> None:
        for actor in self.actors.values():
            update = getattr(actor, "update", None)
            if update is not None:
                update(dt, sim_time_s)

    def close(self) -> None:
        for actor in self.actors.values():
            actor.close()
