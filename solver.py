import abc


class Environment(abc.ABC):
    """Environment class

    This is an abstract class that must be subclassed with application specific methods.

    Attributes:
        source: Starting state of the system.
        target: Goal state of the system.
        explored (set): Set of explored states.
    """

    source = None
    target = None
    explored = set()

    def goal_test(self, state) -> bool:
        """Goal test

        Way to determine whether a given state is a goal state.

        Parameters:
            state: Current state.

        Returns:
            True: If current state is the goal.
            False: If current state is not the goal.
        """
        return state == self.target

    @abc.abstractmethod
    def get_actions(self, state) -> list:
        """Get actions from environment

        Must be implemented in application class.

        Parameters:
            state: Current state.

        Returns:
            actions (list): A list of actions that can be taken in a state.
        """
        ...

    @abc.abstractmethod
    def transition_model(self, state, action):
        """Transition model

        Must be implemented in application class.

        Parameters:
            state: Current state.
            action: Action to be taken.

        Returns:
            new_state: State resulting from performing the action.
        """
        ...

    def cost_to_target(self, state) -> int:
        """Estimate cost to target

        Get estimated cost to reach target state from current state.

        The search will be optimal if this function:
            - is admissible (never overestimates the true cost), and
            - is consistent (for every node n and successor n' with step cost c, h(n) <= h(n') + c)

        Must be implemented if you plan to use one of the informed search algorithms (GREEDY_BFS, A*).

        Parameters:
            state: Current state.

        Returns:
            cost (int): integer representing the estimated cost.
        """
        raise NotImplementedError


class Solver:
    """
    A generic solver that implements various algorithms to perform a search.
    It requires an environment that must be subclassed from the base in this file.

    Attributes:
        environment (Environment): Current application environment subclassed.
    """

    # Supports 8 different search algorithms
    DFS, BFS, GREEDY_BFS, A_STAR, BIDIRECTIONAL_BFS, DIJKSTRA, IDA_STAR, JPS = range(8)

    def __init__(self, environment):
        self.environment = environment

    def search_path(self, algorithm=A_STAR):
        """Search path from source to target

        Returns list of actions that connects source to target using the selected algorithm.

        Parameters:
            algorithm: Algorithm to be used to perform the search.

        Returns:
            path (list): List of actions of the form (state, action).
            None: If there is no possible path.
        """
        if algorithm == self.BIDIRECTIONAL_BFS:
            return self._bidirectional_bfs()
        if algorithm == self.DIJKSTRA:
            return self._dijkstra()
        if algorithm == self.IDA_STAR:
            return self._ida_star()
        if algorithm == self.JPS:
            return self._jps()

        # The algorithm selected determines the type of frontier to be used
        frontier = (
            StackFrontier()
            if algorithm == self.DFS
            else QueueFrontier()
            if algorithm == self.BFS
            else GreedyFrontier(
                lambda node: self.environment.cost_to_target(node.state)
            )
            if algorithm == self.GREEDY_BFS
            else GreedyFrontier(
                lambda node: self.environment.cost_to_target(node.state)
                + node.cost_from_source
            )
        )

        # Initialize frontier with just the starting position
        start = Node(state=self.environment.source, parent=None, action=None)
        frontier.add(start)

        # Initilize an empty explored set
        self.environment.explored = set()

        # Keep looping until solution found
        while True:
            # If there is nothing left in the frontier, then there is no solution
            if frontier.empty():
                return None

            # Choose a node from the frontier (implementation changes according to the type of frontier chosen)
            node = frontier.remove()

            # Process every action that can be taken from current state
            for action in self.environment.get_actions(node.state):
                # Get state resulting from performing given action
                state = self.environment.transition_model(node.state, action)

                if (
                    not frontier.contains_state(state)
                    and state not in self.environment.explored
                ):
                    child = Node(state=state, parent=node, action=action)

                    # If child is the goal, then there is a solution
                    if self.environment.goal_test(child.state):
                        # Returns a list of (state, action) to be taken to reach the target
                        path = []

                        while child.parent is not None:
                            path.append((child.state, child.action))
                            child = child.parent

                        path.reverse()
                        return path
                    else:
                        frontier.add(child)

            # Mark node as explored
            self.environment.explored.add(node.state)

    def _bidirectional_bfs(self):
        """双向BFS搜索

        从起点和终点同时搜索，相遇时停止。
        """
        if self.environment.source == self.environment.target:
            return []

        # 前向搜索（从起点）
        forward_frontier = QueueFrontier()
        forward_start = Node(state=self.environment.source, parent=None, action=None)
        forward_frontier.add(forward_start)
        forward_explored = {self.environment.source: forward_start}

        # 后向搜索（从终点）
        backward_frontier = QueueFrontier()
        backward_start = Node(state=self.environment.target, parent=None, action=None)
        backward_frontier.add(backward_start)
        backward_explored = {self.environment.target: backward_start}

        self.environment.explored = set()

        while not forward_frontier.empty() and not backward_frontier.empty():
            # 前向扩展
            if not forward_frontier.empty():
                f_node = forward_frontier.remove()
                self.environment.explored.add(f_node.state)

                for action in self.environment.get_actions(f_node.state):
                    state = self.environment.transition_model(f_node.state, action)

                    if state not in forward_explored:
                        child = Node(state=state, parent=f_node, action=action)
                        forward_explored[state] = child

                        if state in backward_explored:
                            return self._build_bidirectional_path(
                                child, backward_explored[state]
                            )

                        forward_frontier.add(child)

            # 后向扩展
            if not backward_frontier.empty():
                b_node = backward_frontier.remove()
                self.environment.explored.add(b_node.state)

                for action in self.environment.get_actions(b_node.state):
                    state = self.environment.transition_model(b_node.state, action)

                    if state not in backward_explored:
                        reverse_action = self._reverse_action(action)
                        child = Node(state=state, parent=b_node, action=reverse_action)
                        backward_explored[state] = child

                        if state in forward_explored:
                            return self._build_bidirectional_path(
                                forward_explored[state], child
                            )

                        backward_frontier.add(child)

        return None

    def _reverse_action(self, action):
        """返回相反方向的动作"""
        reverse_map = {"up": "down", "down": "up", "left": "right", "right": "left"}
        return reverse_map.get(action, action)

    def _build_bidirectional_path(self, forward_node, backward_node):
        """构建双向搜索的完整路径"""
        forward_path = []
        node = forward_node
        while node.parent is not None:
            forward_path.append((node.state, node.action))
            node = node.parent
        forward_path.reverse()

        backward_path = []
        node = backward_node
        while node.parent is not None:
            backward_path.append((node.state, node.action))
            node = node.parent

        return forward_path + backward_path

    def _dijkstra(self):
        """Dijkstra算法

        在无权图中效果等同于BFS，但展示了Dijkstra的实现。
        """
        frontier = GreedyFrontier(lambda node: node.cost_from_source)

        start = Node(state=self.environment.source, parent=None, action=None)
        frontier.add(start)

        self.environment.explored = set()

        while not frontier.empty():
            node = frontier.remove()

            if self.environment.goal_test(node.state):
                path = []
                while node.parent is not None:
                    path.append((node.state, node.action))
                    node = node.parent
                path.reverse()
                return path

            if node.state not in self.environment.explored:
                self.environment.explored.add(node.state)

                for action in self.environment.get_actions(node.state):
                    state = self.environment.transition_model(node.state, action)

                    if (
                        state not in self.environment.explored
                        and not frontier.contains_state(state)
                    ):
                        child = Node(state=state, parent=node, action=action)
                        frontier.add(child)

        return None

    def _ida_star(self):
        """IDA*算法

        迭代加深A*，内存友好的A*变体。
        """
        visited_all = set()  # 记录所有访问过的节点用于可视化

        def search(node, g, bound):
            """递归DFS搜索"""
            f = g + self.environment.cost_to_target(node.state)
            if f > bound:
                return f
            if self.environment.goal_test(node.state):
                return node

            min_bound = float("inf")
            for action in self.environment.get_actions(node.state):
                state = self.environment.transition_model(node.state, action)
                child = Node(state=state, parent=node, action=action)

                if state not in self.environment.explored:
                    self.environment.explored.add(state)
                    visited_all.add(state)
                    result = search(child, g + 1, bound)
                    if isinstance(result, Node):
                        return result
                    if result < min_bound:
                        min_bound = result
                    self.environment.explored.remove(state)

            return min_bound

        start = Node(state=self.environment.source, parent=None, action=None)
        bound = self.environment.cost_to_target(self.environment.source)
        self.environment.explored = {self.environment.source}
        visited_all.add(self.environment.source)

        while True:
            result = search(start, 0, bound)
            if isinstance(result, Node):
                # 恢复所有访问过的节点用于显示
                self.environment.explored = visited_all.copy()
                path = []
                while result.parent is not None:
                    path.append((result.state, result.action))
                    result = result.parent
                path.reverse()
                return path
            if result == float("inf"):
                self.environment.explored = visited_all.copy()
                return None
            bound = result

    def _jps(self):
        """JPS (Jump Point Search) 跳点搜索

        优化的A*算法，跳过对称路径，只关注跳点。
        仅适用于均匀代价网格。
        """

        def heuristic(state):
            return abs(state[0] - self.environment.target[0]) + abs(
                state[1] - self.environment.target[1]
            )

        def get_direction(from_state, to_state):
            """获取移动方向"""
            di = max(-1, min(1, to_state[0] - from_state[0]))
            dj = max(-1, min(1, to_state[1] - from_state[1]))
            return (di, dj)

        def is_valid(state):
            """检查位置是否有效"""
            i, j = state
            return (
                0 <= i < self.environment.rows
                and 0 <= j < self.environment.cols
                and state not in self.environment.walls
            )

        def jump(current, direction):
            """沿方向跳跃，寻找跳点"""
            if not is_valid(current):
                return None

            # 将当前节点添加到explored用于可视化
            self.environment.explored.add(current)

            if current == self.environment.target:
                return current

            i, j = current
            di, dj = direction

            # 检查是否有强迫邻居
            if di != 0 and dj == 0:  # 垂直移动
                if (is_valid((i, j + 1)) and not is_valid((i - di, j + 1))) or (
                    is_valid((i, j - 1)) and not is_valid((i - di, j - 1))
                ):
                    return current
            elif di == 0 and dj != 0:  # 水平移动
                if (is_valid((i + 1, j)) and not is_valid((i + 1, j - dj))) or (
                    is_valid((i - 1, j)) and not is_valid((i - 1, j - dj))
                ):
                    return current
            else:  # 对角线移动
                if (is_valid((i + di, j)) and not is_valid((i + di, j - dj))) or (
                    is_valid((i, j + dj)) and not is_valid((i - di, j + dj))
                ):
                    return current
                # 对角线移动时检查水平和垂直方向
                if (
                    jump((i + di, j), (di, 0)) is not None
                    or jump((i, j + dj), (0, dj)) is not None
                ):
                    return current

            next_state = (i + di, j + dj)
            return jump(next_state, direction)

        def get_neighbors(state):
            """获取邻居节点"""
            neighbors = []
            for di in [-1, 0, 1]:
                for dj in [-1, 0, 1]:
                    if di == 0 and dj == 0:
                        continue
                    next_state = (state[0] + di, state[1] + dj)
                    if is_valid(next_state):
                        neighbors.append((next_state, (di, dj)))
            return neighbors

        def identify_successors(node):
            """识别后继跳点"""
            successors = []
            state = node.state

            if node.parent is None:
                neighbors = get_neighbors(state)
            else:
                direction = get_direction(node.parent.state, state)
                neighbors = [(state, direction)]
                # 添加强迫邻居
                for n, d in get_neighbors(state):
                    if n != (state[0] + direction[0], state[1] + direction[1]):
                        neighbors.append((n, d))

            for neighbor, direction in neighbors:
                jump_point = jump(neighbor, direction)
                if (
                    jump_point is not None
                    and jump_point not in self.environment.explored
                ):
                    successors.append(jump_point)

            return successors

        start = Node(state=self.environment.source, parent=None, action=None)
        frontier = GreedyFrontier(
            lambda node: node.cost_from_source + heuristic(node.state)
        )
        frontier.add(start)
        self.environment.explored = set()

        while not frontier.empty():
            node = frontier.remove()

            if self.environment.goal_test(node.state):
                path = []
                while node.parent is not None:
                    path.append((node.state, node.action))
                    node = node.parent
                path.reverse()
                return path

            if node.state not in self.environment.explored:
                self.environment.explored.add(node.state)

                for jump_point in identify_successors(node):
                    if (
                        jump_point not in self.environment.explored
                        and not frontier.contains_state(jump_point)
                    ):
                        action = get_direction(node.state, jump_point)
                        child = Node(state=jump_point, parent=node, action=action)
                        frontier.add(child)

        return None


class Node:
    """Minimal data structure.

    Attributes:
        state: Node state.
        parent (Node): Node that generated this node.
        action: Action applied to parent to get node.
        cost_from_source (int): a path cost from initial state to node.
    """

    def __init__(self, state, parent, action):
        self.state = state
        self.parent = parent
        self.action = action

        # Calculates the cost to reach this node from the source node
        if parent is None:
            self.cost_from_source = 0
        else:
            self.cost_from_source = parent.cost_from_source + 1

    def __str__(self):
        return (
            f"state: {self.state}, action: {self.action}, cost: {self.cost_from_source}"
        )

    def __repr__(self):
        return self.__str__()


class StackFrontier:
    """Stack Frontier (LIFO)

    Frontier class that always expands the deepest node.
    The deepest node is the last one that was added.

    Used in:
        depth-first search algorithm (DFS)

    Attributes:
        list (list): A list of all nodes in the frontier.
    """

    def __init__(self):
        self.list = []

    def __str__(self):
        return str(self.list)

    def add(self, node):
        """Add node

        Parameters:
            node (Node): Node to be added.
        """
        self.list.append(node)

    def contains_state(self, state):
        """Contains state

        Parameters:
            state: State to be checked.

        Returns:
            True: If state is in the frontier.
            False: If state is not in the frontier.
        """
        return any(node.state == state for node in self.list)

    def empty(self):
        """Is empty

        Returns:
            True: If there are no nodes in the frontier.
            False: If there are nodes in the frontier.
        """
        return len(self.list) == 0

    def remove(self):
        """Remove node

        Returns:
            node (Node): The deepest node (last in the list).
        """
        if self.empty():
            raise Exception("Empty frontier")
        else:
            node = self.list[-1]
            self.list = self.list[:-1]
            return node


class QueueFrontier(StackFrontier):
    """Queue Frontier (FIFO)

    Frontier class that always expands the shallowest node.
    The shallowest node is the first one that was added to the list.

    Used in:
        breath-first search algorithm (BFS)

    Attributes:
        list (list): A list of all nodes in the frontier.
    """

    def remove(self):
        """Remove node

        Returns:
            node (Node): The shallowest node (first in the list).
        """
        if self.empty():
            raise Exception("Empty frontier")
        else:
            node = self.list[0]
            self.list = self.list[1:]
            return node


class GreedyFrontier(StackFrontier):
    """Greedy Frontier

    Frontier class that always expands the node that is closest to the goal,
    as estimated by a heuristic function (cost_function).
    It does so by adding them in order using the cost function.

    Used in:
        greedy best-first search algorithm (GREEDY BFS)
        A* algorithm (A STAR)

    Attributes:
        list (list): A list of all nodes in the frontier.
        cost_function (function): Method for calculating the total cost of each node.
    """

    def __init__(self, cost_function):
        super().__init__()
        self.cost_function = cost_function

    def add(self, new):
        """Add node

        Insert a node to the list ordered by the cost function.
        The lower the cost, the higher in the list.

        Parameters:
            new (Node): Node to be added.
        """
        position = 0

        for node in self.list:
            if self.cost_function(new) <= self.cost_function(node):
                position += 1
                continue
            else:
                break

        self.list.insert(position, new)
