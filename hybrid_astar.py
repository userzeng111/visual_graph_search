"""简化 Hybrid A*：在局部规划失败时提供带航向的恢复路径。"""

import heapq
from math import hypot


class HybridAStarPlanner:
    DIRECTIONS = ((-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1))

    def plan(self, start, target, walls, obstacles, rows, cols, initial_heading=2):
        frontier = [(0, 0, start, initial_heading, [])]
        visited = set()
        while frontier:
            _, cost, state, heading, path = heapq.heappop(frontier)
            key = (state, heading)
            if key in visited:
                continue
            visited.add(key)
            if state == target:
                return path, {item[0] for item in visited}
            for turn in (-1, 0, 1):
                next_heading = (heading + turn) % len(self.DIRECTIONS)
                direction = self.DIRECTIONS[next_heading]
                nxt = (state[0] + direction[0], state[1] + direction[1])
                if not self._valid(nxt, walls, obstacles, rows, cols):
                    continue
                next_cost = cost + 1 + abs(turn) * 0.2
                priority = next_cost + hypot(nxt[0] - target[0], nxt[1] - target[1])
                heapq.heappush(frontier, (priority, next_cost, nxt, next_heading, path + [nxt]))
        return [], {item[0] for item in visited}

    @staticmethod
    def _valid(cell, walls, obstacles, rows, cols):
        return 0 <= cell[0] < rows and 0 <= cell[1] < cols and cell not in walls and cell not in obstacles
