from grid import Grid
from tk_visualizer import bfs_node, ucs_node
from gbfs_path import GBFS
from astar_path import AStar
from heuristics import HeuristicType


def run_tests():
    g = Grid(10, 10)
    g.set_start(0, 0)
    g.set_goal(9, 9)
    g.generate_random_obstacles(0.2)

    start = g.start_node
    goal = g.goal_node

    print('Grid:')
    print(g.display())

    bfs_steps, bfs_path = bfs_node(g, start, goal)
    print('BFS path length:', len(bfs_path))

    ucs_steps, ucs_path = ucs_node(g, start, goal)
    print('UCS path length:', len(ucs_path))

    gbfs = GBFS(g, HeuristicType.MANHATTAN)
    gbfs_path = gbfs.search((start.x, start.y), (goal.x, goal.y))
    print('GBFS path length:', len(gbfs_path) if gbfs_path else 0)

    astar = AStar(g, heuristic='manhattan')
    astar_path = astar.search((start.x, start.y), (goal.x, goal.y))
    print('A* path length:', len(astar_path) if astar_path else 0)


if __name__ == '__main__':
    run_tests()
