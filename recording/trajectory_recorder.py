"""Trajectory data written at the configured SDG capture cadence."""

from __future__ import annotations

import csv
from pathlib import Path


class TrajectoryRecorder:
    def __init__(self, path: Path) -> None:
        self._stream = path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._stream)
        self._writer.writerow(
            ["capture_id", "sim_time_s", "x", "y", "z", "qw", "qx", "qy", "qz", "active_task"]
        )
        self._capture_id = 0

    def record(
        self,
        sim_time_s: float,
        position: tuple[float, float, float],
        orientation: tuple[float, float, float, float],
        active_task: str | None,
    ) -> None:
        self._writer.writerow([self._capture_id, sim_time_s, *position, *orientation, active_task or ""])
        self._capture_id += 1

    def close(self) -> None:
        self._stream.close()
