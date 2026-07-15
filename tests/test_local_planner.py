import unittest

from local_planner import DynamicWindowPlanner


class DynamicWindowPlannerTests(unittest.TestCase):
    def test_chooses_a_safe_trajectory_towards_global_reference(self):
        planner = DynamicWindowPlanner(horizon=3, lookahead=3)
        path, explored, target = planner.plan(
            position=(2, 0),
            global_states=[(2, 0), (2, 1), (2, 2), (2, 3), (2, 4)],
            walls={(2, 1)},
            dynamic_obstacles=set(),
            rows=5,
            cols=5,
        )

        self.assertEqual(target, (2, 3))
        self.assertTrue(path)
        self.assertNotIn((2, 1), path)
        self.assertTrue(explored)

    def test_returns_no_path_when_all_neighbours_are_blocked(self):
        planner = DynamicWindowPlanner()
        path, explored, _ = planner.plan(
            position=(1, 1),
            global_states=[(1, 1), (1, 2)],
            walls={(0, 0), (0, 1), (0, 2), (1, 0), (1, 2), (2, 0), (2, 1), (2, 2)},
            dynamic_obstacles=set(),
            rows=3,
            cols=3,
        )

        self.assertEqual(path, [])
        self.assertEqual(explored, set())


if __name__ == "__main__":
    unittest.main()
