"""Replay renderer interface reserved for high-quality offline shots."""

from __future__ import annotations

from pathlib import Path


class ReplayRenderer:
    def __init__(self, source_run: Path) -> None:
        self.source_run = source_run

    def render(self, output_dir: Path) -> Path:
        raise NotImplementedError(
            "Offline USD replay is intentionally an adapter boundary; use the live hero capture until a render farm profile is configured."
        )
