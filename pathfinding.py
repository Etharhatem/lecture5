"""Game pathfinding on a grid map: Dijkstra/BFS baseline, then A* (heuristic search).

Grid format (list of strings):
  '#'  wall            '.'  open floor (cost 1)
  '2'-'9' terrain cost (e.g. mud/forest)
  'S'  start           'G'  goal
Input : grid map        Output: path for the character [(row, col), ...]
"""
import heapq
import math
import random

STRAIGHT = [(-1, 0), (1, 0), (0, -1), (0, 1)]
DIAGONAL = [(-1, -1), (-1, 1), (1, -1), (1, 1)]


def parse_grid(rows):
    """Return (cost_grid, start, goal). cost 0 means wall."""
    cost, start, goal = [], None, None
    for r, line in enumerate(rows):
        row = []
        for c, ch in enumerate(line):
            if ch == "#":
                row.append(0)
            elif ch == "S":
                start = (r, c); row.append(1)
            elif ch == "G":
                goal = (r, c); row.append(1)
            elif ch.isdigit() and ch != "0" and ch != "1":
                row.append(int(ch))
            else:
                row.append(1)
        cost.append(row)
    return cost, start, goal


def neighbors(cost, node, diagonal=False):
    """Yield (neighbor, step_cost). Diagonals can't cut wall corners."""
    r, c = node
    H, W = len(cost), len(cost[0])
    for dr, dc in STRAIGHT:
        nr, nc = r + dr, c + dc
        if 0 <= nr < H and 0 <= nc < W and cost[nr][nc]:
            yield (nr, nc), cost[nr][nc]
    if diagonal:
        for dr, dc in DIAGONAL:
            nr, nc = r + dr, c + dc
            if (0 <= nr < H and 0 <= nc < W and cost[nr][nc]
                    and cost[r][nc] and cost[nr][c]):
                yield (nr, nc), cost[nr][nc] * math.sqrt(2)


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def octile(a, b):
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dx + dy) + (math.sqrt(2) - 2) * min(dx, dy)


def _search(cost, start, goal, heuristic, diagonal):
    """Generic best-first search. heuristic=0 -> Dijkstra, else A*.
    Returns (path or None, total_cost, nodes_expanded)."""
    g = {start: 0.0}
    parent = {start: None}
    pq = [(heuristic(start, goal), 0.0, start)]
    closed, expanded = set(), 0
    while pq:
        _, gc, u = heapq.heappop(pq)
        if u in closed:
            continue
        closed.add(u)
        expanded += 1
        if u == goal:
            path = []
            while u is not None:
                path.append(u); u = parent[u]
            return path[::-1], gc, expanded
        for v, w in neighbors(cost, u, diagonal):
            ng = gc + w
            if ng < g.get(v, math.inf):
                g[v], parent[v] = ng, u
                heapq.heappush(pq, (ng + heuristic(v, goal), ng, v))
    return None, math.inf, expanded


def dijkstra(cost, start, goal, diagonal=False):
    return _search(cost, start, goal, lambda a, b: 0, diagonal)


def astar(cost, start, goal, diagonal=False):
    h = octile if diagonal else manhattan
    return _search(cost, start, goal, h, diagonal)


def find_path(rows, diagonal=False):
    """Convenience: parse the map and return the A* path for the character."""
    cost, s, g = parse_grid(rows)
    return astar(cost, s, g, diagonal)[0]


def render(rows, path):
    out = [list(r) for r in rows]
    for r, c in (path or [])[1:-1]:
        out[r][c] = "*"
    return ["".join(r) for r in out]


def random_map(n, wall_prob=0.25, seed=1):
    rnd = random.Random(seed)
    rows = [["#" if rnd.random() < wall_prob else "." for _ in range(n)] for _ in range(n)]
    rows[0][0], rows[-1][-1] = "S", "G"
    return ["".join(r) for r in rows]


if __name__ == "__main__":
    demo = [
        "S..#......",
        ".#.#.####.",
        ".#...#....",
        ".#####.##.",
        "......#..G",
    ]
    cost, s, g = parse_grid(demo)
    path, total, _ = astar(cost, s, g)
    print("\n".join(render(demo, path)), f"\ncost={total}, steps={len(path)-1}\n")

    print(f"{'map':>8} {'Dijkstra nodes':>15} {'A* nodes':>9} {'saved':>7}  same cost")
    for n in (30, 60, 100, 150):
        cost, s, g = parse_grid(random_map(n))
        pd, cd, nd = dijkstra(cost, s, g)
        pa, ca, na = astar(cost, s, g)
        if pd is None:
            continue
        print(f"{n}x{n:<4} {nd:>15} {na:>9} {1-na/nd:>6.0%}  {abs(cd-ca)<1e-9}")
