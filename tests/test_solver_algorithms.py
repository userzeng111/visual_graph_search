import unittest

from solver import Environment, Solver


class GridEnv(Environment):
    def __init__(self, rows=5, cols=5, source=(0, 0), target=(4, 4), walls=None):
        self.rows = rows
        self.cols = cols
        self.source = source
        self.target = target
        self.walls = set(walls or [])
        self.explored = set()

    def get_actions(self, state):
        actions = set()
        if state[0] > 0:
            actions.add("up")
        if state[0] < self.rows - 1:
            actions.add("down")
        if state[1] > 0:
            actions.add("left")
        if state[1] < self.cols - 1:
            actions.add("right")
        return actions

    def transition_model(self, state, action):
        i, j = state
        if action == "up":
            nxt = (i - 1, j)
        elif action == "down":
            nxt = (i + 1, j)
        elif action == "left":
            nxt = (i, j - 1)
        elif action == "right":
            nxt = (i, j + 1)
        else:
            raise ValueError(f"非法动作: {action!r}")

        return state if nxt in self.walls else nxt

    def cost_to_target(self, state):
        return abs(state[0] - self.target[0]) + abs(state[1] - self.target[1])


class DecoupledDisplayEnv(GridEnv):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.considered = []
        self.traversed = set()

    def peek_transition(self, state, action):
        return super().transition_model(state, action)

    def transition_model(self, state, action):
        raise AssertionError("搜索逻辑不应直接调用带显示副作用的 transition_model")

    def on_state_considered(self, state):
        self.considered.append(state)
        self.traversed.add(state)

    def on_state_expanded(self, state):
        self.traversed.add(state)


def assert_path_is_valid(testcase, env, path):
    testcase.assertIsNotNone(path)
    state = env.source
    for next_state, action in path:
        testcase.assertIn(action, env.get_actions(state))
        testcase.assertEqual(env.peek_transition(state, action), next_state)
        state = next_state
    testcase.assertEqual(state, env.target)


class SolverAlgorithmTests(unittest.TestCase):
    def test_bidirectional_bfs_returns_valid_path(self):
        env = GridEnv(walls={(1, 1), (1, 2), (2, 1)})
        path = Solver(env).search_path(Solver.BIDIRECTIONAL_BFS)

        assert_path_is_valid(self, env, path)

    def test_jps_finds_path_on_simple_four_direction_grid(self):
        env = GridEnv(walls={(1, 1), (1, 2), (2, 1)})
        path = Solver(env).search_path(Solver.JPS)

        assert_path_is_valid(self, env, path)

    def test_algorithms_use_peek_transition_for_search_logic(self):
        algorithms = [
            Solver.DFS,
            Solver.BFS,
            Solver.GREEDY_BFS,
            Solver.A_STAR,
            Solver.BIDIRECTIONAL_BFS,
            Solver.DIJKSTRA,
            Solver.IDA_STAR,
            Solver.JPS,
        ]

        for algorithm in algorithms:
            env = DecoupledDisplayEnv(walls={(1, 1), (1, 2), (2, 1)})
            path = Solver(env).search_path(algorithm)
            assert_path_is_valid(self, env, path)
            self.assertTrue(env.considered)
            self.assertIn(env.source, env.traversed)
            self.assertTrue(env.explored.issubset(env.traversed))


if __name__ == "__main__":
    unittest.main()
