from pathlib import Path
import unittest

from scenario_runner.config import ScenarioConfigError, load_scenario


class ScenarioConfigTests(unittest.TestCase):
    def test_inspection_scenario_is_supported(self) -> None:
        path = Path(__file__).parents[1] / "scenarios" / "warehouse_inspection.yaml"
        scenario = load_scenario(path)
        self.assertEqual(scenario["scenario"]["name"], "warehouse_inspection_01")
        self.assertEqual(len(scenario["tasks"]), 7)

    def test_fulfillment_blueprint_is_rejected_until_adapters_exist(self) -> None:
        path = Path(__file__).parents[1] / "scenarios" / "warehouse_fulfillment.yaml"
        with self.assertRaises(ScenarioConfigError):
            load_scenario(path)


if __name__ == "__main__":
    unittest.main()
