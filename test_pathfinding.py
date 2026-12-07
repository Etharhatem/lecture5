import math
import unittest

from pathfinding import (parse_grid, astar, dijkstra, find_path, random_map,
                         manhattan)

OPEN = ["S...", "....", "...G"]
MAZE = ["S.#...", "..#.#.", "..#.#.", "....#G"]
BLOCKED = ["S#G"]


class TestPathfinding(unittest.TestCase):
    def test_open_grid_length(self):
        p = find_path(OPEN)
        self.assertEqual(p[0], (0, 0)); self.assertEqual(p[-1], (2, 3))
        self.assertEqual(len(p) - 1, 5)

    def test_path_is_valid(self):
        cost, s, g = parse_grid(MAZE)
        p, total, _ = astar(cost, s, g)
        for a, b in zip(p, p[1:]):
            self.assertEqual(manhattan(a, b), 1)
            self.assertTrue(cost[b[0]][b[1]])
        self.assertEqual(p[-1], g)

    def test_no_path(self):
        cost, s, g = parse_grid(BLOCKED)
        self.assertIsNone(astar(cost, s, g)[0])

    def test_start_equals_goal(self):
        cost, s, _ = parse_grid(OPEN)
        self.assertEqual(astar(cost, s, s)[0], [s])

    def test_terrain_cost_avoided(self):
        rows = ["S999G",
                "....."]
        cost, s, g = parse_grid(rows)
        p, total, _ = astar(cost, s, g)
        self.assertEqual(total, 6)               # goes around the mud (cost 9 each)
        self.assertTrue(all(r == 1 or c in (0, 4) for r, c in p))

    def test_diagonal_shorter_and_no_corner_cutting(self):
        cost, s, g = parse_grid(OPEN)
        _, total, _ = astar(cost, s, g, diagonal=True)
        self.assertAlmostEqual(total, 2 * math.sqrt(2) + 1)
        rows = ["S#", "#G"]                       # diagonal blocked by corners
        cost, s, g = parse_grid(rows)
        self.assertIsNone(astar(cost, s, g, diagonal=True)[0])

    def test_astar_optimal_and_cheaper_than_dijkstra(self):
        for seed in range(5):
            cost, s, g = parse_grid(random_map(40, 0.25, seed))
            pd, cd, nd = dijkstra(cost, s, g)
            pa, ca, na = astar(cost, s, g)
            self.assertEqual(pd is None, pa is None)
            if pd:
                self.assertAlmostEqual(cd, ca)
                self.assertLessEqual(na, nd)


if __name__ == "__main__":
    unittest.main()
