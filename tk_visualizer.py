import time
import tkinter as tk
from tkinter import ttk
from collections import deque
import heapq
from heuristics import HeuristicType, get_heuristic
from astar_path import AStar
from gbfs_path import GBFS
from grid import Grid, NodeType

CELL_SIZE = 20
PADDING = 2

class TkVisualizer:
    def __init__(self, rows=20, cols=20):
        self.rows = rows
        self.cols = cols
        self.grid = Grid(rows, cols)
        # default start/goal
        self.grid.set_start(0, 0)
        self.grid.set_goal(cols - 1, rows - 1)

        self.root = tk.Tk()
        self.root.title("Pathfinding Visualizer (Tkinter)")

        self.controls_frame = ttk.Frame(self.root)
        self.controls_frame.pack(side=tk.TOP, fill=tk.X)

        self.canvas = tk.Canvas(self.root, width=cols * CELL_SIZE, height=rows * CELL_SIZE, bg='white')
        self.canvas.pack(side=tk.TOP)
        self.canvas.bind('<Button-1>', self.on_left_click)
        self.canvas.bind('<Button-3>', self.on_right_click)

        # Controls
        ttk.Label(self.controls_frame, text="Rows:").pack(side=tk.LEFT)
        self.rows_var = tk.IntVar(value=rows)
        ttk.Entry(self.controls_frame, width=4, textvariable=self.rows_var).pack(side=tk.LEFT)
        ttk.Label(self.controls_frame, text="Cols:").pack(side=tk.LEFT)
        self.cols_var = tk.IntVar(value=cols)
        ttk.Entry(self.controls_frame, width=4, textvariable=self.cols_var).pack(side=tk.LEFT)
        ttk.Button(self.controls_frame, text="Resize Grid", command=self.resize_grid).pack(side=tk.LEFT)

        ttk.Label(self.controls_frame, text="Algorithm:").pack(side=tk.LEFT, padx=(8,0))
        self.algo_var = tk.StringVar(value='BFS')
        ttk.Combobox(self.controls_frame, textvariable=self.algo_var, values=['BFS','UCS','GBFS','A*'], width=8).pack(side=tk.LEFT)

        ttk.Label(self.controls_frame, text="Heuristic:").pack(side=tk.LEFT, padx=(8,0))
        self.heur_var = tk.StringVar(value=HeuristicType.MANHATTAN.name)
        ttk.Combobox(self.controls_frame, textvariable=self.heur_var, values=[h.name for h in HeuristicType], width=10).pack(side=tk.LEFT)

        ttk.Label(self.controls_frame, text="Density:").pack(side=tk.LEFT, padx=(8,0))
        self.density_var = tk.DoubleVar(value=0.3)
        ttk.Scale(self.controls_frame, variable=self.density_var, from_=0.0, to=0.8, orient=tk.HORIZONTAL).pack(side=tk.LEFT)
        ttk.Button(self.controls_frame, text="Randomize", command=self.randomize).pack(side=tk.LEFT)
        ttk.Button(self.controls_frame, text="Clear Obstacles", command=self.clear_obstacles).pack(side=tk.LEFT)

        ttk.Button(self.controls_frame, text="Run", command=self.run_search).pack(side=tk.LEFT, padx=(8,0))
        ttk.Button(self.controls_frame, text="Step", command=self.run_step).pack(side=tk.LEFT)

        # Metrics
        self.metrics_var = tk.StringVar(value="Nodes Expanded: 0 | Path Cost: 0 | Time(ms): 0")
        ttk.Label(self.root, textvariable=self.metrics_var).pack(side=tk.TOP, pady=(4,0))

        self.rects = [[None for _ in range(cols)] for __ in range(rows)]
        self.draw_grid()

        self.steps = []
        self.path = []
        self.current_step = 0

    def resize_grid(self):
        r = self.rows_var.get()
        c = self.cols_var.get()
        if r <= 0 or c <= 0:
            return
        self.rows = r
        self.cols = c
        self.grid = Grid(self.rows, self.cols)
        self.grid.set_start(0,0)
        self.grid.set_goal(self.cols-1, self.rows-1)
        self.canvas.config(width=self.cols * CELL_SIZE, height=self.rows * CELL_SIZE)
        self.rects = [[None for _ in range(self.cols)] for __ in range(self.rows)]
        self.draw_grid()

    def draw_grid(self):
        self.canvas.delete('all')
        for y in range(self.rows):
            for x in range(self.cols):
                x1 = x * CELL_SIZE + PADDING
                y1 = y * CELL_SIZE + PADDING
                x2 = x1 + CELL_SIZE - PADDING*2
                y2 = y1 + CELL_SIZE - PADDING*2
                rect = self.canvas.create_rectangle(x1, y1, x2, y2, fill=self._color_for(x,y), outline='gray')
                self.rects[y][x] = rect

    def _color_for(self, x, y):
        node = self.grid.get_node(x,y)
        if node.node_type == NodeType.START:
            return 'green'
        if node.node_type == NodeType.GOAL:
            return 'red'
        if node.node_type == NodeType.OBSTACLE:
            return 'black'
        return 'white'

    def on_left_click(self, event):
        x = event.x // CELL_SIZE
        y = event.y // CELL_SIZE
        if not (0 <= x < self.cols and 0 <= y < self.rows):
            return
        # Toggle obstacle
        node = self.grid.get_node(x,y)
        if node.node_type == NodeType.OBSTACLE:
            self.grid.set_obstacle(x,y,False)
        else:
            self.grid.set_obstacle(x,y,True)
        self.canvas.itemconfig(self.rects[y][x], fill=self._color_for(x,y))

    def on_right_click(self, event):
        x = event.x // CELL_SIZE
        y = event.y // CELL_SIZE
        if not (0 <= x < self.cols and 0 <= y < self.rows):
            return
        # Right-click cycles: start -> goal -> empty
        node = self.grid.get_node(x,y)
        if node.node_type == NodeType.START:
            # set goal here
            self.grid.set_goal(x,y)
        elif node.node_type == NodeType.GOAL:
            # clear
            self.grid.set_obstacle(x,y,False)
        else:
            # set start
            self.grid.set_start(x,y)
        self.draw_grid()

    def randomize(self):
        density = self.density_var.get()
        self.grid.clear_obstacles()
        self.grid.generate_random_obstacles(density)
        self.draw_grid()
    def clear_obstacles(self):
        self.grid.clear_obstacles()
        self.draw_grid()

    def run_search(self):
        algo = self.algo_var.get()
        heuristic = HeuristicType[self.heur_var.get()]
        start = self.grid.start_node
        goal = self.grid.goal_node
        if not start or not goal:
            return
        print(f"run_search called: algo={algo}, start=({start.x},{start.y}), goal=({goal.x},{goal.y})")
        self.grid.reset_search_state()
        start_time = time.time()
        if algo == 'BFS':
            steps, path = bfs_node(self.grid, start, goal)
        elif algo == 'UCS':
            steps, path = ucs_node(self.grid, start, goal)
        elif algo == 'GBFS':
            gbfs = GBFS(self.grid, heuristic)
            path = gbfs.search((start.x, start.y), (goal.x, goal.y)) or []
            steps = gbfs.get_steps() if hasattr(gbfs, 'get_steps') else []
        elif algo == 'A*':
            hname = 'manhattan' if heuristic == HeuristicType.MANHATTAN else 'euclidean'
            astar = AStar(self.grid, heuristic=hname)
            path = astar.search((start.x, start.y), (goal.x, goal.y)) or []
            steps = astar.get_steps() if hasattr(astar, 'get_steps') else []
        else:
            steps, path = bfs_node(self.grid, start, goal)
        end_time = time.time()
        elapsed_ms = int((end_time - start_time) * 1000)
        nodes_expanded = len(steps[-1]['explored']) if steps else 0
        path_cost = len(path)-1 if path else 0
        self.metrics_var.set(f"Nodes Expanded: {nodes_expanded} | Path Cost: {path_cost} | Time(ms): {elapsed_ms}")
        print(f"search finished: algo={algo}, steps={len(steps)}, path_len={len(path) if path else 0}, time_ms={elapsed_ms}")
        self.path = path
        self.current_step = 0
        self.animate()

    def run_step(self):
        if not self.steps:
            self.run_search()
            return
        if self.current_step < len(self.steps):
            step = self.steps[self.current_step]
            self._render_step(step)
            self.current_step += 1
        else:
            self.draw_final_path()

    def animate(self):
        self.current_step = 0
        def _step():
            if self.current_step < len(self.steps):
                step = self.steps[self.current_step]
                self._render_step(step)
                self.current_step += 1
                self.root.after(50, _step)
            else:
                self.draw_final_path()
        _step()

    def _render_step(self, step):
        explored = step.get('explored', set())
        frontier = step.get('frontier', set())
        current = step.get('current', None)
        path_set = set(self.path) if self.path else set()
        for y in range(self.rows):
            for x in range(self.cols):
                node = self.grid.get_node(x, y)
                fill = self._color_for(x, y)
                coord = (x, y)
                if coord in path_set and node.node_type not in (NodeType.START, NodeType.GOAL):
                    fill = 'cyan'
                elif coord == current and node.node_type not in (NodeType.START, NodeType.GOAL):
                    fill = 'orange'
                elif coord in frontier and node.node_type not in (NodeType.START, NodeType.GOAL):
                    fill = 'yellow'
                elif coord in explored and node.node_type not in (NodeType.START, NodeType.GOAL):
                    fill = 'lightblue'
                self.canvas.itemconfig(self.rects[y][x], fill=fill)

    def draw_final_path(self):
        if not self.path:
            return
        for coord in self.path:
            x, y = coord
            node = self.grid.get_node(x, y)
            if node.node_type in (NodeType.START, NodeType.GOAL):
                continue
            self.canvas.itemconfig(self.rects[y][x], fill='cyan')

    def start(self):
        self.root.mainloop()


# Algorithm implementations for Node-based Grid

def bfs_node(grid: Grid, start_node, goal_node):
    explored = set()
    frontier = deque()
    frontier_set = set()
    parent = {}
    steps = []
    frontier.append((start_node.x, start_node.y))
    frontier_set.add((start_node.x, start_node.y))
    parent[(start_node.x, start_node.y)] = None

    while frontier:
        current = frontier.popleft()
        steps.append({'explored': set(explored), 'frontier': set(frontier_set), 'current': current})
        if current == (goal_node.x, goal_node.y):
            path = _reconstruct_from_parent(parent, current)
            return steps, path
        explored.add(current)
        if current in frontier_set:
            frontier_set.discard(current)
        node = grid.get_node(*current)
        for nb in grid.get_neighbors(node.x, node.y):
            coord = (nb.x, nb.y)
            if coord not in explored and coord not in frontier_set:
                frontier.append(coord)
                frontier_set.add(coord)
                parent[coord] = current
    return steps, []


def ucs_node(grid: Grid, start_node, goal_node):
    explored = set()
    frontier_heap = []
    frontier_set = set()
    parent = {}
    cost = {}
    steps = []
    start = (start_node.x, start_node.y)
    goal = (goal_node.x, goal_node.y)
    heapq.heappush(frontier_heap, (0, start))
    frontier_set.add(start)
    parent[start] = None
    cost[start] = 0

    while frontier_heap:
        curr_cost, current = heapq.heappop(frontier_heap)
        if current in explored:
            continue
        steps.append({'explored': set(explored), 'frontier': set(frontier_set), 'current': current})
        if current == goal:
            path = _reconstruct_from_parent(parent, current)
            return steps, path
        explored.add(current)
        if current in frontier_set:
            frontier_set.discard(current)
        node = grid.get_node(*current)
        for nb in grid.get_neighbors(node.x, node.y):
            coord = (nb.x, nb.y)
            new_cost = curr_cost + 1
            if coord not in cost or new_cost < cost[coord]:
                cost[coord] = new_cost
                parent[coord] = current
                heapq.heappush(frontier_heap, (new_cost, coord))
                frontier_set.add(coord)
    return steps, []


# GBFS logic moved to gbfs_path.py; keep _reconstruct_from_parent helper below


def _reconstruct_from_parent(parent, current):
    path = []
    while current is not None:
        path.append(current)
        current = parent.get(current)
    path.reverse()
    return path
