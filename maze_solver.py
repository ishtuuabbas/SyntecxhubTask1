"""
Syntecxhub AI Internship - Project 1: Maze Solver using A* Search
-----------------------------------------------------------------
Maze legend:  '#' wall | '.' open | 'S' start | 'G' goal
"""

import argparse
import heapq
import math
import sys

# ---------- Heuristics ----------
def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def euclidean(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])

HEURISTICS = {"manhattan": manhattan, "euclidean": euclidean}

# ---------- Maze representation ----------
class Maze:
    """Grid maze; every open cell (row, col) is a node, neighbours are 4-directional."""

    def __init__(self, text):
        self.grid = [list(line) for line in text.strip("\n").splitlines() if line.strip()]
        if not self.grid:
            raise ValueError("Maze is empty.")
        width = len(self.grid[0])
        if any(len(r) != width for r in self.grid):
            raise ValueError("All maze rows must have the same length.")
        self.rows, self.cols = len(self.grid), width
        self.start = self.goal = None
        for r, row in enumerate(self.grid):
            for c, ch in enumerate(row):
                if ch == "S":
                    self.start = (r, c)
                elif ch == "G":
                    self.goal = (r, c)
        if self.start is None or self.goal is None:
            raise ValueError("Maze must contain both 'S' (start) and 'G' (goal).")

    def is_open(self, pos):
        r, c = pos
        return 0 <= r < self.rows and 0 <= c < self.cols and self.grid[r][c] != "#"

    def neighbors(self, pos):
        r, c = pos
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nxt = (r + dr, c + dc)
            if self.is_open(nxt):
                yield nxt

    def render(self, explored=(), path=()):
        """Console visualisation: o = explored, * = final path."""
        out = []
        explored, path = set(explored), set(path)
        for r in range(self.rows):
            line = []
            for c in range(self.cols):
                ch = self.grid[r][c]
                if ch in "SG#":
                    line.append(ch)
                elif (r, c) in path:
                    line.append("*")
                elif (r, c) in explored:
                    line.append("o")
                else:
                    line.append(" " if ch == "." else ch)
            out.append("".join(line))
        return "\n".join(out)

# ---------- A* search ----------
def astar(maze, heuristic="manhattan"):
    """
    Returns (path, explored_order, cost).
    path is None if the goal is unreachable.
    """
    h = HEURISTICS[heuristic]
    start, goal = maze.start, maze.goal
    counter = 0  # tie-breaker so heap never compares tuples of positions
    open_heap = [(h(start, goal), counter, start)]
    g_score = {start: 0}
    came_from = {}
    closed, explored_order = set(), []

    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        closed.add(current)
        explored_order.append(current)

        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path, explored_order, g_score[goal]

        for nb in maze.neighbors(current):
            tentative = g_score[current] + 1
            if tentative < g_score.get(nb, float("inf")):
                g_score[nb] = tentative
                came_from[nb] = current
                counter += 1
                heapq.heappush(open_heap, (tentative + h(nb, goal), counter, nb))

    return None, explored_order, None  # unreachable

# ---------- Optional matplotlib plot ----------
def plot(maze, explored, path, title):
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("(matplotlib not installed - skipping plot. Run: pip install matplotlib)")
        return
    img = [[1 if maze.grid[r][c] == "#" else 0 for c in range(maze.cols)] for r in range(maze.rows)]
    fig, ax = plt.subplots()
    ax.imshow(img, cmap="Greys")
    if explored:
        ax.scatter([c for r, c in explored], [r for r, c in explored], c="lightblue", s=40, label="explored")
    if path:
        ax.plot([c for r, c in path], [r for r, c in path], c="red", linewidth=2, label="path")
    ax.scatter(*maze.start[::-1], c="green", s=120, marker="s", label="start")
    ax.scatter(*maze.goal[::-1], c="gold", s=160, marker="*", label="goal")
    ax.set_title(title)
    ax.legend(loc="upper right", fontsize=7)
    plt.show()


# ---------- Runner ----------
def solve_and_report(maze, heuristic="manhattan", show_plot=False):
    path, explored, cost = astar(maze, heuristic)
    print(f"Heuristic: {heuristic} | Start: {maze.start} | Goal: {maze.goal}")
    print(maze.render(explored, path or ()))
    if path is None:
        print(f"\nNo path exists: the goal is unreachable. (Nodes explored: {len(explored)})")
    else:
        print(f"\nShortest path found! Length: {cost} steps | Nodes explored: {len(explored)}")
        print("Path:", " -> ".join(map(str, path)))
    if show_plot:
        plot(maze, explored, path, f"A* ({heuristic})")
    print("-" * 50)
    return path


DEMO_SOLVABLE = """
S.#.........
.##.#######.
....#.....#.
.####.###.#.
......#...#.
.######.###.
........#..G
"""

DEMO_UNREACHABLE = """
S..#....
...#....
####....
...#..G.
"""

def main():
    ap = argparse.ArgumentParser(description="Maze solver using A* search")
    ap.add_argument("file", nargs="?", help="maze text file (omit to run demos)")
    ap.add_argument("--heuristic", choices=HEURISTICS, default="manhattan")
    ap.add_argument("--plot", action="store_true", help="show a matplotlib plot")
    args = ap.parse_args()

    try:
        if args.file:
            with open(args.file) as f:
                solve_and_report(Maze(f.read()), args.heuristic, args.plot)
        else:
            print("DEMO 1: solvable maze")
            solve_and_report(Maze(DEMO_SOLVABLE), args.heuristic, args.plot)
            print("DEMO 2: unreachable goal")
            solve_and_report(Maze(DEMO_UNREACHABLE), args.heuristic, args.plot)
    except (OSError, ValueError) as e:
        sys.exit(f"Error: {e}")


if __name__ == "__main__":
    main()
