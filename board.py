import random

import pygame

from solver import Environment


class Board(Environment):
    """带独立全局/局部可视化图层的栅格环境。"""

    EMPTY = (12, 15, 22)
    WALL = (71, 77, 91)
    GLOBAL_EXPLORED = (56, 83, 116)
    LOCAL_EXPLORED = (118, 68, 130)
    GLOBAL_PATH = (255, 207, 64)
    LOCAL_PATH = (89, 220, 255)
    EXECUTED_PATH = (91, 235, 176)
    DYNAMIC_OBSTACLE = (255, 119, 78)
    SOURCE = (93, 220, 128)
    TARGET = (255, 98, 118)
    ROBOT = (245, 245, 245)

    def __init__(self, screen, origin, size, rows=50, cols=50):
        self.screen = screen
        self.origin = origin
        self.size = size
        self.rows = rows
        self.cols = cols
        self.search_layer = "global"
        self.set_grid_size(rows, cols)

    def set_grid_size(self, rows, cols):
        self.rows = rows
        self.cols = cols
        self.cell_size = min(self.size[0] / self.cols, self.size[1] / self.rows)
        self.reset()

    def reset(self):
        self.walls = set()
        self.dynamic_obstacles = []
        self.source = None
        self.target = None
        self.robot = None
        self.global_path = []
        self.local_path = []
        self.executed_path = []
        self.global_traversed = set()
        self.local_traversed = set()
        self.traversed = set()
        self.explored = set()
        self.path = []

    def clean(self, clear_global=True):
        if clear_global:
            self.global_path = []
            self.global_traversed = set()
            self.path = []
            self.executed_path = []
        self.local_path = []
        self.local_traversed = set()
        self.traversed = set()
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
        return self.peek_transition(state, action)

    def peek_transition(self, state, action):
        offsets = {"up": (-1, 0), "down": (1, 0), "left": (0, -1), "right": (0, 1)}
        di, dj = offsets[action]
        nxt = (state[0] + di, state[1] + dj)
        return state if nxt in self.walls else nxt

    def on_state_considered(self, state):
        if state in self.walls or state in (self.source, self.target):
            return
        self.traversed.add(state)
        if self.search_layer == "global":
            self.global_traversed.add(state)
        else:
            self.local_traversed.add(state)

    def on_state_expanded(self, state):
        self.on_state_considered(state)

    def cost_to_target(self, cell):
        return abs(cell[0] - self.target[0]) + abs(cell[1] - self.target[1])

    def generate_maze(self, density=0.20, seed=None):
        """生成起终点距离和静态主路径质量均受约束的随机地图。"""
        self.reset()
        rng = random.Random(seed)
        self.random_seed = seed if seed is not None else rng.randrange(1, 2**31)
        rng = random.Random(self.random_seed)
        positions = [(row, col) for row in range(self.rows) for col in range(self.cols)]
        wall_count = int(self.rows * self.cols * density)
        minimum_distance = max(12, int(max(self.rows, self.cols) * 1.2))
        for _ in range(60):
            self.source = (rng.randrange(0, max(1, self.rows // 4)), rng.randrange(0, max(1, self.cols // 4)))
            self.target = (
                rng.randrange(max(0, self.rows - max(1, self.rows // 4)), self.rows),
                rng.randrange(max(0, self.cols - max(1, self.cols // 4)), self.cols),
            )
            if self._manhattan(self.source, self.target) < minimum_distance:
                continue
            protected = {self.source, self.target}
            self.walls = set()
            rng.shuffle(positions)
            for position in positions:
                if len(self.walls) >= wall_count:
                    break
                if position not in protected:
                    self.walls.add(position)
            static_path = self._static_path()
            if static_path and len(static_path) >= minimum_distance + 1:
                break
        else:
            self.walls = set()
        self.robot = self.source

    def place_dynamic_obstacles(self, global_states, count=None):
        """让动态障碍从主路径侧方出发并横穿主路径，确保局部避障可观察。"""
        self.dynamic_obstacles = []
        if len(global_states) < 16:
            return
        default_count = max(2, min(4, self.rows // 25 + 1))
        target_count = max(1, min(12, count if count is not None else default_count))
        if target_count == 1:
            anchors = [int(len(global_states) * 0.55)]
        else:
            anchors = [
                int(len(global_states) * (0.25 + index * 0.63 / (target_count - 1)))
                for index in range(target_count)
            ]
        for index in anchors:
            if len(self.dynamic_obstacles) >= target_count:
                break
            item = self._crossing_obstacle(global_states, index)
            if item:
                self.dynamic_obstacles.append(item)

    def _crossing_obstacle(self, states, index):
        anchor = states[index]
        previous = states[max(0, index - 1)]
        direction = (anchor[0] - previous[0], anchor[1] - previous[1])
        perpendicular = (direction[1], -direction[0])
        if perpendicular == (0, 0):
            return None
        occupied = self.dynamic_positions()
        for distance in (4, 3, 5, 2):
            for sign in (-1, 1):
                start = (
                    anchor[0] + perpendicular[0] * distance * sign,
                    anchor[1] + perpendicular[1] * distance * sign,
                )
                velocity = (-perpendicular[0] * sign, -perpendicular[1] * sign)
                if self._dynamic_start_is_valid(start, velocity, occupied):
                    for step in range(5):
                        lane_cell = (start[0] + velocity[0] * step, start[1] + velocity[1] * step)
                        self.walls.discard(lane_cell)
                    return {"position": start, "velocity": velocity, "anchor": anchor}
        return None

    def _dynamic_start_is_valid(self, start, velocity, occupied):
        if not (0 <= start[0] < self.rows and 0 <= start[1] < self.cols):
            return False
        if start in occupied or start in (self.source, self.target, self.robot):
            return False
        for step in range(1, 5):
            cell = (start[0] + velocity[0] * step, start[1] + velocity[1] * step)
            if not (0 <= cell[0] < self.rows and 0 <= cell[1] < self.cols):
                return False
        return True

    def _static_path(self):
        """生成阶段的 BFS 校验路径，不参与实际全局规划展示。"""
        frontier = [self.source]
        parents = {self.source: None}
        while frontier:
            state = frontier.pop(0)
            if state == self.target:
                path = []
                while state is not None:
                    path.append(state)
                    state = parents[state]
                return list(reversed(path))
            for action in self.get_actions(state):
                nxt = self.peek_transition(state, action)
                if nxt not in parents:
                    parents[nxt] = state
                    frontier.append(nxt)
        return []

    @staticmethod
    def _manhattan(left, right):
        return abs(left[0] - right[0]) + abs(left[1] - right[1])

    def update_dynamic_obstacles(self):
        occupied = {item["position"] for item in self.dynamic_obstacles}
        for item in self.dynamic_obstacles:
            position = item["position"]
            velocity = item["velocity"]
            nxt = (position[0] + velocity[0], position[1] + velocity[1])
            invalid = (
                not (0 <= nxt[0] < self.rows and 0 <= nxt[1] < self.cols)
                or nxt in self.walls
                or nxt in (self.source, self.target, self.robot)
                or nxt in occupied - {position}
            )
            if invalid:
                velocity = (-velocity[0], -velocity[1])
                item["velocity"] = velocity
                nxt = (position[0] + velocity[0], position[1] + velocity[1])
            if 0 <= nxt[0] < self.rows and 0 <= nxt[1] < self.cols and nxt not in self.walls and nxt not in occupied - {position}:
                item["position"] = nxt

    def global_states(self):
        return [self.source] + [state for state, _ in self.global_path] if self.source else []

    def dynamic_positions(self):
        return {item["position"] for item in self.dynamic_obstacles}

    def expand_orthogonal_trajectory(self, start, trajectory):
        """将局部规划器的斜向输出安全展开为四邻接执行轨迹。"""
        current = start
        expanded = []
        occupied = self.dynamic_positions()
        for target in trajectory:
            vertical = [(row, current[1]) for row in self._between(current[0], target[0])]
            horizontal = [(target[0], col) for col in self._between(current[1], target[1])]
            vertical_first = vertical + [(target[0], col) for col in self._between(current[1], target[1])]
            horizontal_first = [(current[0], col) for col in self._between(current[1], target[1])]
            horizontal_first += [(row, target[1]) for row in self._between(current[0], target[0])]
            choices = (vertical_first, horizontal_first) if current[0] != target[0] else (horizontal_first,)
            choice = next((item for item in choices if self._trajectory_is_safe(item, occupied)), None)
            if choice is None:
                return []
            expanded.extend(choice)
            current = target
        return expanded

    @staticmethod
    def _between(source, target):
        step = 1 if target > source else -1
        return range(source + step, target + step, step) if source != target else ()

    def _trajectory_is_safe(self, trajectory, occupied):
        return all(
            0 <= cell[0] < self.rows
            and 0 <= cell[1] < self.cols
            and cell not in self.walls
            and cell not in occupied
            for cell in trajectory
        )

    def cell_at_pixel(self, point):
        x, y = point
        col = int((x - self.origin[0]) / self.cell_size)
        row = int((y - self.origin[1]) / self.cell_size)
        if 0 <= row < self.rows and 0 <= col < self.cols:
            return row, col
        return None

    def draw(self):
        global_path_states = {state for state, _ in self.global_path}
        local_path_states = set(self.local_path)
        executed_path_states = set(self.executed_path)
        dynamic_positions = self.dynamic_positions()
        for row in range(self.rows):
            for col in range(self.cols):
                position = (row, col)
                color = self._cell_color(position, global_path_states, local_path_states, executed_path_states, dynamic_positions)
                rect = pygame.Rect(
                    int(self.origin[0] + col * self.cell_size),
                    int(self.origin[1] + row * self.cell_size),
                    max(1, int(self.cell_size) + 1), max(1, int(self.cell_size) + 1),
                )
                pygame.draw.rect(self.screen, color, rect)
                if self.cell_size >= 10:
                    pygame.draw.rect(self.screen, (38, 44, 55), rect, 1)

    def _cell_color(self, position, global_path, local_path, executed_path, dynamic_positions):
        if position == self.robot:
            return self.ROBOT
        if position == self.source:
            return self.SOURCE
        if position == self.target:
            return self.TARGET
        if position in dynamic_positions:
            return self.DYNAMIC_OBSTACLE
        if position in self.walls:
            return self.WALL
        if position in local_path:
            return self.LOCAL_PATH
        if position in executed_path:
            return self.EXECUTED_PATH
        if position in global_path:
            return self.GLOBAL_PATH
        if position in self.local_traversed:
            return self.LOCAL_EXPLORED
        if position in self.global_traversed:
            return self.GLOBAL_EXPLORED
        return self.EMPTY
