"""基于全局参考线的 Frenet-Lattice 局部轨迹规划器。"""

from math import hypot


class FrenetLatticePlanner:
    """在参考线弧长方向与横向偏移方向采样候选轨迹。"""

    def __init__(self, horizon=8, lateral_offsets=(-3, -2, -1, 0, 1, 2, 3)):
        self.horizon = horizon
        self.lateral_offsets = lateral_offsets

    def plan(self, position, global_states, walls, dynamic_obstacles, rows, cols):
        if len(global_states) < 2:
            return [], set(), position
        nearest = min(range(len(global_states)), key=lambda index: self._distance(position, global_states[index]))
        target_index = min(nearest + self.horizon, len(global_states) - 1)
        target = global_states[target_index]
        candidates = []
        for offset in self.lateral_offsets:
            trajectory = self._sample_trajectory(
                global_states, nearest, target_index, offset, walls, dynamic_obstacles, rows, cols,
            )
            if trajectory:
                candidates.append((offset, trajectory))
        explored = {cell for _, trajectory in candidates for cell in trajectory}
        if not candidates:
            return [], explored, target
        _, best = min(
            candidates,
            key=lambda item: self._cost(item[0], item[1], target, dynamic_obstacles),
        )
        return best, explored, target

    def _sample_trajectory(self, reference, start, end, offset, walls, obstacles, rows, cols):
        trajectory = []
        steps = max(2, end - start)
        for step in range(1, steps + 1):
            progress = step / steps
            index = min(start + step, end)
            center = reference[index]
            before = reference[max(0, index - 1)]
            after = reference[min(len(reference) - 1, index + 1)]
            tangent = (after[0] - before[0], after[1] - before[1])
            length = hypot(*tangent) or 1
            normal = (tangent[1] / length, -tangent[0] / length)
            smooth_offset = offset * (3 * progress**2 - 2 * progress**3)
            cell = (round(center[0] + normal[0] * smooth_offset), round(center[1] + normal[1] * smooth_offset))
            if not self._valid(cell, walls, obstacles, rows, cols):
                return []
            if not trajectory or cell != trajectory[-1]:
                trajectory.append(cell)
        return trajectory

    def _cost(self, offset, trajectory, target, obstacles):
        endpoint = trajectory[-1]
        target_cost = self._distance(endpoint, target) * 8
        lateral_cost = abs(offset) * 2
        smoothness_cost = sum(self._distance(left, right) for left, right in zip(trajectory, trajectory[1:]))
        clearance = min((self._distance(cell, obstacle) for cell in trajectory for obstacle in obstacles), default=6)
        return target_cost + lateral_cost + smoothness_cost - min(clearance, 6) * 1.5

    @staticmethod
    def _valid(cell, walls, obstacles, rows, cols):
        return 0 <= cell[0] < rows and 0 <= cell[1] < cols and cell not in walls and cell not in obstacles

    @staticmethod
    def _distance(left, right):
        return hypot(left[0] - right[0], left[1] - right[1])
