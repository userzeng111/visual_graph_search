"""局部路径规划器。

本模块提供一个适合栅格演示的离散动态窗口法（DWA）。它并非车辆控制器的
完整替代，而是把速度采样、有限预测轨迹、碰撞检测和评分函数完整地呈现出来，
方便与全局规划器配合演示。
"""

from math import hypot


class DynamicWindowPlanner:
    """在机器人附近采样短轨迹的局部规划器。"""

    DIRECTIONS = (
        (-1, 0), (1, 0), (0, -1), (0, 1),
        (-1, -1), (-1, 1), (1, -1), (1, 1),
    )

    def __init__(self, horizon=4, lookahead=8):
        self.horizon = horizon
        self.lookahead = lookahead

    def plan(self, position, global_states, walls, dynamic_obstacles, rows, cols):
        """返回最佳局部轨迹、全部候选轨迹的覆盖格与目标参考点。"""
        target = self._reference_target(position, global_states)
        occupied = set(dynamic_obstacles)
        candidates = []

        for velocity in self.DIRECTIONS:
            trajectory = self._predict(position, velocity, walls, occupied, rows, cols)
            if not trajectory:
                continue
            candidates.append(trajectory)

        explored = {cell for trajectory in candidates for cell in trajectory}
        if not candidates:
            return [], explored, target

        best = max(
            candidates,
            key=lambda trajectory: self._score(trajectory, target, occupied),
        )
        return best, explored, target

    def _reference_target(self, position, global_states):
        if not global_states:
            return position
        closest_index = min(
            range(len(global_states)),
            key=lambda index: self._distance(position, global_states[index]),
        )
        return global_states[min(closest_index + self.lookahead, len(global_states) - 1)]

    def _predict(self, position, velocity, walls, occupied, rows, cols):
        current = position
        trajectory = []
        for _ in range(self.horizon):
            nxt = (current[0] + velocity[0], current[1] + velocity[1])
            if not self._valid(nxt, walls, occupied, rows, cols):
                break
            trajectory.append(nxt)
            current = nxt
        return trajectory

    def _score(self, trajectory, target, occupied):
        endpoint = trajectory[-1]
        target_score = -self._distance(endpoint, target) * 8
        progress_score = len(trajectory) * 2
        clearance = min(
            (self._distance(cell, obstacle) for cell in trajectory for obstacle in occupied),
            default=6,
        )
        clearance_score = min(clearance, 6) * 1.5
        return target_score + progress_score + clearance_score

    @staticmethod
    def _valid(cell, walls, occupied, rows, cols):
        return (
            0 <= cell[0] < rows
            and 0 <= cell[1] < cols
            and cell not in walls
            and cell not in occupied
        )

    @staticmethod
    def _distance(left, right):
        return hypot(left[0] - right[0], left[1] - right[1])
