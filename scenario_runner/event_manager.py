"""Append-only mission event stream for video alignment and debugging."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


class EventManager:
    def __init__(self, path: Path) -> None:
        self._stream = path.open("w", encoding="utf-8")
        self.events: list[dict[str, Any]] = []
        self.current_time_s = 0.0

    def emit(self, sim_time_s: float, event_type: str, **data: Any) -> None:
        if sim_time_s == 0.0 and self.current_time_s > 0.0:
            sim_time_s = self.current_time_s
        event = {"sim_time_s": round(sim_time_s, 3), "event": event_type, **data}
        self.events.append(event)
        self._stream.write(json.dumps(event, ensure_ascii=True) + "\n")
        self._stream.flush()
        print(f"[EVENT {sim_time_s:07.3f}] {event_type} {data}".rstrip())

    def set_time(self, sim_time_s: float) -> None:
        self.current_time_s = float(sim_time_s)

    def close(self) -> None:
        self._stream.close()
