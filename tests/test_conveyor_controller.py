import unittest

from controllers.conveyor_controller import ConveyorController


class ConveyorControllerTests(unittest.TestCase):
    def test_transport_only_advances_when_running(self) -> None:
        conveyor = ConveyorController(0.35)
        self.assertEqual(conveyor.advance(1.0), 0.0)
        conveyor.start()
        self.assertAlmostEqual(conveyor.advance(2.0), 0.70)
        self.assertAlmostEqual(conveyor.state.belt_distance_m, 0.70)
        conveyor.stop()
        self.assertEqual(conveyor.advance(1.0), 0.0)

    def test_handoff_is_counted(self) -> None:
        conveyor = ConveyorController(0.35)
        conveyor.deliver_carton()
        self.assertEqual(conveyor.state.cartons_delivered, 1)


if __name__ == "__main__":
    unittest.main()
