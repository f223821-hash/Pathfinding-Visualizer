import math
from heuristics import manhattan_distance, euclidean_distance

class RBFS:
    def __init__(self, grid, heuristic='manhattan'):
        self.grid = grid
        self.heuristic_name = heuristic
        self.heuristic = manhattan_distance if heuristic == 'manhattan' else euclidean_distance
        self.steps = []
        self.parent = {}
        self.g = {}

    def search(self, start, goal):
        self.steps.clear()
        self.parent.clear()
        self.g.clear()

        start_node = self.grid.get_node(*start)
        goal_node = self.grid.get_node(*goal)
        if not start_node or not goal_node:
            return None

        self.parent[start] = None
        self.g[start] = 0

        INF = float('inf')

        def heuristic_val(node):
            return self.heuristic(node[0], node[1], goal[0], goal[1])

        def expand(node):
            succ = []
            for nb in self.grid.get_neighbors(node[0], node[1]):
                coord = (nb.x, nb.y)
                tentative_g = self.g.get(node, math.inf) + 1
                if coord not in self.g or tentative_g < self.g[coord]:
                    self.g[coord] = tentative_g
                    self.parent[coord] = node
                f = self.g[coord] + heuristic_val(coord)
                succ.append((f, coord))
            return succ

        def rbfs(node, f_limit):
            self.steps.append({'explored': set(self.g.keys()), 'frontier': set([node]), 'current': node})
            if node == goal:
                return self._reconstruct_path(goal), True, 0
            successors = expand(node)
            if not successors:
                return [], False, INF
            successors.sort(key=lambda x: x[0])
            while True:
                best_f, best_node = successors[0]
                if best_f > f_limit:
                    return [], False, best_f
                alternative = successors[1][0] if len(successors) > 1 else INF
                path, found, best_f_new = rbfs(best_node, min(f_limit, alternative))
                successors[0] = (best_f_new, best_node)
                successors.sort(key=lambda x: x[0])
                if found:
                    return path, True, best_f_new

        path, found, _ = rbfs(start, INF)
        return path if found else []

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
        return self._reconstruct_path(self.grid.start_node if self.grid.start_node else None)
