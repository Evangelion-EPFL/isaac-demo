import unittest

from scenario_runner.behavior_tree import BehaviorContext, BehaviorNode, NodeStatus, SequenceNode


class FixedNode(BehaviorNode):
    def __init__(self, statuses):
        self.statuses = iter(statuses)

    def tick(self, context, dt):
        return next(self.statuses)


class BehaviorTreeTests(unittest.TestCase):
    def test_sequence_keeps_running_child_and_advances(self):
        first = FixedNode([NodeStatus.RUNNING, NodeStatus.SUCCESS])
        second = FixedNode([NodeStatus.SUCCESS])
        tree = SequenceNode([first, second])
        context = BehaviorContext(None, None, None)
        self.assertEqual(tree.tick(context, 0.02), NodeStatus.RUNNING)
        self.assertEqual(tree.tick(context, 0.02), NodeStatus.SUCCESS)

    def test_sequence_propagates_failure(self):
        tree = SequenceNode([FixedNode([NodeStatus.FAILURE]), FixedNode([NodeStatus.SUCCESS])])
        self.assertEqual(tree.tick(BehaviorContext(None, None, None), 0.02), NodeStatus.FAILURE)


if __name__ == "__main__":
    unittest.main()
