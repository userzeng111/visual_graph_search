import os
import unittest

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import pygame

from board import Board
from solver import Solver


class MapGenerationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        pygame.init()
        cls.screen = pygame.display.set_mode((200, 200))

    @classmethod
    def tearDownClass(cls):
        pygame.quit()

    def test_random_map_keeps_distant_endpoints_and_places_crossing_obstacles(self):
        board = Board(self.screen, (0, 0), (200, 200), 50, 50)
        board.generate_maze(seed=20260715)
        distance = abs(board.source[0] - board.target[0]) + abs(board.source[1] - board.target[1])
        path = Solver(board).search_path(Solver.A_STAR)

        self.assertGreaterEqual(distance, 60)
        self.assertIsNotNone(path)
        board.global_path = path
        board.place_dynamic_obstacles(board.global_states())
        self.assertGreaterEqual(len(board.dynamic_obstacles), 2)
        self.assertTrue(all(item["position"] not in board.walls for item in board.dynamic_obstacles))

    def test_executed_path_is_preserved_when_only_local_state_is_reset(self):
        board = Board(self.screen, (0, 0), (200, 200), 25, 25)
        board.executed_path = [(1, 1), (1, 2)]
        board.local_path = [(1, 3)]
        board.clean(clear_global=False)

        self.assertEqual(board.executed_path, [(1, 1), (1, 2)])
        self.assertEqual(board.local_path, [])

    def test_executed_path_has_priority_over_global_reference_color(self):
        board = Board(self.screen, (0, 0), (200, 200), 25, 25)
        board.global_path = [((2, 2), "right")]
        board.executed_path = [(2, 2)]

        color = board._cell_color((2, 2), {(2, 2)}, set(), {(2, 2)}, set())
        self.assertEqual(color, Board.EXECUTED_PATH)

    def test_diagonal_local_step_expands_to_safe_orthogonal_steps(self):
        board = Board(self.screen, (0, 0), (200, 200), 10, 10)
        self.assertEqual(board.expand_orthogonal_trajectory((4, 4), [(3, 5)]), [(3, 4), (3, 5)])

        board.walls = {(3, 4)}
        self.assertEqual(board.expand_orthogonal_trajectory((4, 4), [(3, 5)]), [(4, 5), (3, 5)])

        board.walls = {(3, 4), (4, 5)}
        self.assertEqual(board.expand_orthogonal_trajectory((4, 4), [(3, 5)]), [])


if __name__ == "__main__":
    unittest.main()
