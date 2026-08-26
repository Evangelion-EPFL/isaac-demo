"""Scenario file loading and small schema checks kept independent of Isaac Sim."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml


class ScenarioConfigError(ValueError):
    """Raised when a scenario cannot be safely executed."""


def load_scenario(path: Path) -> dict[str, Any]:
    if not path.is_file():
        raise ScenarioConfigError(f"Scenario file does not exist: {path}")
    with path.open("r", encoding="utf-8") as stream:
        scenario = yaml.safe_load(stream)
    if not isinstance(scenario, dict):
        raise ScenarioConfigError("Scenario must be a YAML mapping.")
    for key in ("scenario", "environment", "actors", "tasks"):
        if key not in scenario:
            raise ScenarioConfigError(f"Scenario is missing required field: {key}")
    if not scenario["tasks"]:
        raise ScenarioConfigError("Scenario needs at least one task.")
    supported = {
        "wait", "navigate", "inspect", "conveyor", "conveyor_transport", "palletize", "pick", "place", "wait_event"
    }
    unsupported = {task.get("type") for task in scenario["tasks"]} - supported
    if unsupported:
        kinds = ", ".join(sorted(str(kind) for kind in unsupported))
        raise ScenarioConfigError(
            f"Supported task types are {sorted(supported)}; received: {kinds}."
        )
    return scenario
