import heapq
from heuristics import manhattan_distance, euclidean_distance


class AStar:
    """A* implementation that works with the GUI's Grid class (grid.Grid).

    Expects `grid` to provide `get_node(x,y)` and `get_neighbors(x,y)` returning Node objects.
    """
    def __init__(self, grid, heuristic='manhattan'):
        self.grid = grid
        self.heuristic_name = heuristic
        self.heuristic = manhattan_distance if heuristic == 'manhattan' else euclidean_distance
        self.explored = set()
        self.frontier = set()
        self.parent = {}
        self.cost = {}
        self.steps = []
        self.path = []

    def search(self, start, goal):
        # start/goal are tuples (x,y)
        self.explored.clear()
        self.frontier.clear()
        self.parent.clear()
        self.cost.clear()
        self.steps.clear()
        self.path.clear()

        start_node = self.grid.get_node(*start)
        goal_node = self.grid.get_node(*goal)
        if not start_node or not goal_node:
            return None
        if start_node.node_type == start_node.node_type.OBSTACLE or goal_node.node_type == goal_node.node_type.OBSTACLE:
            return None

        open_heap = []
        g = {start: 0}
        f = {start: self.heuristic(start[0], start[1], goal[0], goal[1])}
        heapq.heappush(open_heap, (f[start], start))
        self.frontier.add(start)
        self.parent[start] = None
        self.cost[start] = 0

        while open_heap:
            _, current = heapq.heappop(open_heap)
            if current in self.explored:
                continue

            self.steps.append({'explored': set(self.explored), 'frontier': set(self.frontier), 'current': current})

            if current == goal:
                self.path = self._reconstruct_path(goal)
                return self.path

            self.explored.add(current)
            if current in self.frontier:
                self.frontier.discard(current)

            for nb in self.grid.get_neighbors(current[0], current[1]):
                neighbor = (nb.x, nb.y)
                new_cost = g[current] + 1
                if neighbor not in g or new_cost < g[neighbor]:
                    g[neighbor] = new_cost
                    h = self.heuristic(neighbor[0], neighbor[1], goal[0], goal[1])
                    f_val = new_cost + h
                    heapq.heappush(open_heap, (f_val, neighbor))
                    self.frontier.add(neighbor)
                    self.parent[neighbor] = current
                    self.cost[neighbor] = new_cost

        return None

    def _reconstruct_path(self, goal):
        path = []
        current = goal
        while current is not None:
            path.append(current)
            current = self.parent.get(current)
        path.reverse()
        return path

    def get_steps(self):
        return self.steps

    def get_path(self):
        return self.path
