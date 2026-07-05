import heapq
from heuristics import HeuristicType, get_heuristic

class GBFS:
    def __init__(self, grid, heuristic: HeuristicType):
        self.grid = grid
        self.heuristic = get_heuristic(heuristic)
        self.steps = []
        self.parent = {}
        self.explored = set()
        self.frontier = set()

    def search(self, start, goal):
        # start, goal are tuples
        self.steps.clear()
        self.parent.clear()
        self.explored.clear()
        self.frontier.clear()

        start_node = self.grid.get_node(*start)
        goal_node = self.grid.get_node(*goal)
        if not start_node or not goal_node:
            return []

        open_heap = []
        start_coord = (start_node.x, start_node.y)
        heapq.heappush(open_heap, (self.heuristic(start_coord[0], start_coord[1], goal[0], goal[1]), start_coord))
        self.frontier.add(start_coord)
        self.parent[start_coord] = None

        while open_heap:
            _, current = heapq.heappop(open_heap)
            if current in self.explored:
                continue
            self.steps.append({'explored': set(self.explored), 'frontier': set(self.frontier), 'current': current})
            if current == goal:
                return self._reconstruct_from_parent(current)
            self.explored.add(current)
            if current in self.frontier:
                self.frontier.discard(current)
            node = self.grid.get_node(*current)
            for nb in self.grid.get_neighbors(node.x, node.y):
                coord = (nb.x, nb.y)
                if coord in self.explored:
                    continue
                if coord not in self.frontier:
                    self.parent[coord] = current
                    heapq.heappush(open_heap, (self.heuristic(coord[0], coord[1], goal[0], goal[1]), coord))
                    self.frontier.add(coord)
        return []

    def _reconstruct_from_parent(self, current):
        path = []
        while current is not None:
            path.append(current)
            current = self.parent.get(current)
        path.reverse()
        return path

    def get_steps(self):
        return self.steps

    def get_path(self):
        # not stored persistently here
        return []
