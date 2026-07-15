import unittest

from hybrid_astar import HybridAStarPlanner


class HybridAStarTests(unittest.TestCase):
    def test_finds_a_heading_constrained_recovery_path(self):
        path, explored = HybridAStarPlanner().plan((4, 0), (4, 5), {(4, 2)}, set(), 8, 8)
        self.assertTrue(path)
        self.assertEqual(path[-1], (4, 5))
        self.assertNotIn((4, 2), path)
        self.assertTrue(explored)


if __name__ == "__main__":
    unittest.main()
