#!/usr/bin/env python3
"""Resolve every USD dependency used by a scenario and print PASS/FAIL."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from scenario_runner.config import load_scenario
from scenario_runner.scene_builder import WarehouseSceneBuilder


def main() -> int:
    parser = argparse.ArgumentParser(description="Check scenario asset dependencies.")
    parser.add_argument("--scenario", required=True, type=Path)
    args = parser.parse_args()
    scenario = load_scenario(args.scenario.resolve())

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    try:
        builder = WarehouseSceneBuilder(
            scenario["environment"]["usd"], scenario.get("assets", {}).get("required_files", [])
        )
        builder.validate()
        report = builder.dependency_report()
        asset_policy = scenario.get("assets", {})
        if report["unresolved"] and asset_policy.get("allow_unresolved", False):
            report["status"] = "PARTIAL" if report["unresolved"] <= int(asset_policy.get("max_unresolved", 0)) else "FAIL"
            report["max_unresolved"] = int(asset_policy.get("max_unresolved", 0))
        print(json.dumps(report, indent=2, ensure_ascii=True))
        print(f"STATUS {report['status']} unresolved={report['unresolved']}")
        return 0 if report["status"] in {"PASS", "PARTIAL"} else 1
    finally:
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())
