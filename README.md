# Game Pathfinding

A grid-based character navigation engine. Given a grid map it returns the
path for the character from start to goal. **A\*** (A-Star) heuristic search
reduces the number of explored nodes compared with the Dijkstra baseline,
while still returning an optimal path.

## Files
- `pathfinding.py` – map parser, Dijkstra baseline, A*, path renderer, benchmark
- `test_pathfinding.py` – unit tests (7 tests)

## Input / Output
- **In:** grid map (list of strings)
  `#` wall, `.` floor, `2`-`9` terrain cost, `S` start, `G` goal
- **Out:** path for the character: `[(row, col), ...]` (or `None` if unreachable)

```python
from pathfinding import find_path
path = find_path(["S..#", ".#..", "...G"])            # 4-directional
path = find_path(["S..#", ".#..", "...G"], diagonal=True)
```

## Run
```bash
python pathfinding.py             # demo map + Dijkstra vs A* benchmark
python -m unittest -v             # tests
```

## How It Works
1. **Baseline (Dijkstra):** expands nodes by lowest cost so far `g(n)`;
   it explores in all directions, including away from the goal.
2. **A\*:** expands by `f(n) = g(n) + h(n)`, where `h` estimates the remaining
   distance to the goal, so the search is pulled toward the goal.
   - 4-directional movement: Manhattan distance
   - 8-directional movement: octile distance (diagonal cost = sqrt(2))
   - Both heuristics are admissible, so the path found is optimal.
3. Diagonal moves cannot cut through wall corners; terrain digits add movement cost.

## Results (random maps, 25% walls)
| Map | Dijkstra nodes | A* nodes | Saved |
|---|---|---|---|
| 30x30 | 688 | 345 | 50% |
| 60x60 | 2687 | 1401 | 48% |
| 100x100 | 7373 | 3229 | 56% |
| 150x150 | 16723 | 6405 | 62% |

Both find paths of identical cost; A* explores roughly half the nodes.
