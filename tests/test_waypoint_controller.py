import unittest

from controllers.waypoint_controller import WaypointController


class WaypointControllerTests(unittest.TestCase):
    def test_world_target_becomes_forward_body_command(self) -> None:
        commands = []
        controller = WaypointController(
            pose_provider=lambda: ((0.0, 0.0, 0.5), (1.0, 0.0, 0.0, 0.0)),
            command_sink=lambda *command: commands.append(command),
            max_forward_speed_mps=0.75,
            max_lateral_speed_mps=0.35,
            max_yaw_rate_rps=0.75,
        )
        controller.set_target((2.0, 0.0), tolerance_m=0.2)
        controller.update()
        self.assertEqual(commands[-1], (0.75, 0.0, 0.0))

    def test_controller_stops_inside_tolerance(self) -> None:
        commands = []
        controller = WaypointController(
            pose_provider=lambda: ((1.9, 0.0, 0.5), (1.0, 0.0, 0.0, 0.0)),
            command_sink=lambda *command: commands.append(command),
            max_forward_speed_mps=0.75,
            max_lateral_speed_mps=0.35,
            max_yaw_rate_rps=0.75,
        )
        controller.set_target((2.0, 0.0), tolerance_m=0.2)
        controller.update()
        self.assertTrue(controller.reached_target)
        self.assertEqual(commands[-1], (0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
