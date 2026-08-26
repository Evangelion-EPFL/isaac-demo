import unittest

from scenario_runner.metric_manager import MetricManager


class MetricManagerTests(unittest.TestCase):
    def test_business_and_motion_metrics(self) -> None:
        tasks = [
            {"id": "n1", "type": "navigate", "target": [3.0, 4.0]},
            {"id": "i1", "type": "inspect", "duration_seconds": 2.0},
        ]
        metrics = MetricManager(tasks, [0.0, 0.0, 0.8])
        metrics.observe_pose((0.0, 0.0, 0.5), (1.0, 0.0, 0.0, 0.0), 0.1)
        metrics.observe_pose((0.3, 0.4, 0.5), (1.0, 0.0, 0.0, 0.0), 0.1)
        metrics.task_completed("navigate", 0.2)
        metrics.task_completed("inspect")
        metrics.inspect_tick(2.0)
        report = metrics.build_report(
            "SUCCESS",
            3.0,
            None,
            {
                "min_task_completion_ratio": 1.0,
                "min_waypoint_success_ratio": 1.0,
                "min_inspection_completion_ratio": 1.0,
                "min_route_efficiency": 0.5,
                "max_duration_seconds": 5.0,
                "max_final_waypoint_error_m": 0.5,
                "min_robot_height_m": 0.25,
                "max_robot_tilt_degrees": 60.0,
            },
        )
        self.assertEqual(report["task_completion_ratio"], 1.0)
        self.assertEqual(report["waypoint_success_ratio"], 1.0)
        self.assertEqual(report["inspection_completion_ratio"], 1.0)
        self.assertEqual(report["planned_route_length_m"], 5.0)
        self.assertEqual(report["route_length_m"], 0.5)
        self.assertEqual(report["max_speed_mps"], 5.0)
        self.assertTrue(report["evaluation_passed"])
        self.assertTrue(all(report["criteria"].values()))


if __name__ == "__main__":
    unittest.main()
