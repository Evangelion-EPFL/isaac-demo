#!/usr/bin/env python3
"""CLI entry point for the scenario-driven warehouse demonstration."""

from __future__ import annotations

import argparse
from pathlib import Path

from scenario_runner.runner import ScenarioRunner


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run an Isaac Sim warehouse scenario.")
    parser.add_argument("--scenario", required=True, type=Path, help="Scenario YAML file.")
    parser.add_argument("--output-dir", type=Path, default=None, help="Optional run output directory.")
    parser.add_argument(
        "--headless",
        default=True,
        action=argparse.BooleanOptionalAction,
        help="Run without the Isaac Sim UI (default: true).",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    runner = ScenarioRunner(args.scenario, output_dir=args.output_dir, headless=args.headless)
    return runner.run()


if __name__ == "__main__":
    raise SystemExit(main())
