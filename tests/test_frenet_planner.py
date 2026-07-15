import unittest

from frenet_planner import FrenetLatticePlanner


class FrenetLatticePlannerTests(unittest.TestCase):
    def test_samples_a_lateral_trajectory_when_reference_is_blocked(self):
        planner = FrenetLatticePlanner(horizon=6)
        reference = [(5, column) for column in range(12)]
        trajectory, explored, target = planner.plan(
            position=(5, 0),
            global_states=reference,
            walls=set(),
            dynamic_obstacles={(5, 3)},
            rows=12,
            cols=12,
        )

        self.assertEqual(target, (5, 6))
        self.assertTrue(trajectory)
        self.assertNotIn((5, 3), trajectory)
        self.assertTrue(any(cell[0] != 5 for cell in trajectory))
        self.assertTrue(explored)


if __name__ == "__main__":
    unittest.main()
