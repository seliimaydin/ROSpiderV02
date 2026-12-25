"""Search cores behave as in the literature, on toy grids. No Gazebo; needs rclpy msgs (run in the container)."""
import math
import os
import sys

import numpy as np
import pytest

pytest.importorskip('rclpy')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from astar_planner import astar  # noqa: E402
from dijkstra_planner import dijkstra  # noqa: E402
from dlite_planner import DStarLite  # noqa: E402
from planner_base import inflate, octile, successors  # noqa: E402
from rrtstar_planner import rrt_star, segment_free  # noqa: E402


def random_grid(rng, n=25, density=0.25):
    occ = (rng.random((n, n)) < density).astype(np.uint8)
    return occ


def cost(occ, path):
    """Sum of edge costs; fails if a step is not a legal move."""
    total = 0.0
    for a, b in zip(path, path[1:]):
        step = dict(successors(occ, a)).get(b)
        assert step is not None, f"illegal move {a} -> {b}"
        total += step
    return total


def free_pair(rng, occ):
    free = np.argwhere(occ == 0).tolist()
    a, b = rng.choice(len(free), 2, replace=False)
    return tuple(free[a]), tuple(free[b])


def test_no_corner_cutting_and_symmetric_moves():
    occ = np.ones((3, 3), dtype=np.uint8)
    occ[0][0] = occ[1][1] = 0
    assert dict(successors(occ.tolist(), (0, 0))) == {}          # diagonal gap between two walls
    rng = np.random.default_rng(0)
    occ = random_grid(rng).tolist()
    for x in range(len(occ)):
        for y in range(len(occ)):
            for nb, c in successors(occ, (x, y)):
                assert dict(successors(occ, nb)).get((x, y)) == c


def test_octile_is_consistent():
    occ = np.zeros((10, 10), dtype=np.uint8).tolist()
    goal = (7, 3)
    for x in range(10):
        for y in range(10):
            for nb, c in successors(occ, (x, y)):
                assert octile((x, y), goal) <= c + octile(nb, goal) + 1e-12


@pytest.mark.parametrize('seed', range(20))
def test_astar_and_dijkstra_find_the_same_optimal_cost(seed):
    rng = np.random.default_rng(seed)
    grid = random_grid(rng)
    occ = grid.tolist()
    s, g = free_pair(rng, grid)
    pa, ea = astar(occ, s, g)
    pd, ed, closed = dijkstra(occ, s, g)
    assert (pa is None) == (pd is None)
    if pa:
        assert pa[0] == s and pa[-1] == g
        assert cost(occ, pa) == pytest.approx(cost(occ, pd))
        assert ea <= ed                                   # the heuristic never expands more
        assert ed == len(closed)                          # each cell expanded once


@pytest.mark.parametrize('seed', range(15))
def test_dstar_lite_matches_fresh_astar_while_map_and_start_change(seed):
    rng = np.random.default_rng(seed)
    grid = random_grid(rng, n=30, density=0.2)
    s, g = free_pair(rng, grid)
    dl = DStarLite(grid.tolist(), s, g)
    path, first = dl.replan(grid.tolist(), s, [])
    for step in range(12):
        ref, _ = astar(grid.tolist(), s, g)
        assert (path is None) == (ref is None), f"step {step}"
        if path is None:
            break
        assert path[0] == s and path[-1] == g
        assert cost(grid.tolist(), path) == pytest.approx(cost(grid.tolist(), ref))
        # Robot moves a few cells along the path, then the map changes (cells appear and disappear).
        s = path[min(3, len(path) - 1)]
        prev = grid.copy()
        for _ in range(8):
            x, y = rng.integers(0, 30, 2)
            if (x, y) not in (s, g):
                grid[x, y] ^= 1
        changed = [tuple(c) for c in np.argwhere(grid != prev).tolist()]
        path, _ = dl.replan(grid.tolist(), s, changed)


def test_dstar_lite_reuses_its_search():
    rng = np.random.default_rng(3)
    grid = random_grid(rng, n=40, density=0.15)
    s, g = (0, 0), (39, 39)
    grid[s] = grid[g] = 0
    dl = DStarLite(grid.tolist(), s, g)
    path, first = dl.replan(grid.tolist(), s, [])
    assert path is not None
    _, again = dl.replan(grid.tolist(), path[2], [])            # moved, map unchanged
    assert again < first / 10


def greenhouse_grid(res=0.05, size=3.0, inflation=0.15):
    """greenhouse.world walls and beds, inflated like the planners do."""
    w = int(round(size / res))
    off = w * res / 2
    hits = np.zeros((w, w), dtype=bool)
    xs = (np.arange(w) + 0.5) * res - off
    X, Y = np.meshgrid(xs, xs, indexing='ij')
    hits |= (np.abs(X) >= 1.125) | (np.abs(Y) >= 1.425)
    for bx in (-0.6, 0.0, 0.6):
        for by in (-0.6, 0.6):
            hits |= (np.abs(X - bx) <= 0.075) & (np.abs(Y - by) <= 0.375)
    return inflate(hits, int(round(inflation / res))).astype(np.uint8), res, off


@pytest.mark.parametrize('seed', range(3))
def test_rrt_star_tree_is_consistent_and_never_crosses_a_wall(seed):
    grid, res, off = greenhouse_grid()
    rng = np.random.default_rng(seed)
    start, goal = (-0.9, 0.75), (0.3, -0.6)
    path, (xy, parent, _, n) = rrt_star(grid, res, off, start, goal, 1500, 0.2, 0.05, rng)
    # Every edge of the tree is collision free and no node is inside an obstacle.
    for k in range(1, n):
        assert segment_free(grid, res, off, xy[parent[k]], xy[k])
    assert path is not None
    assert path[0] == pytest.approx(start) and path[-1] == pytest.approx(goal)
    for a, b in zip(path, path[1:]):
        assert segment_free(grid, res, off, a, b)


def test_rrt_star_costs_stay_consistent_after_rewiring():
    """cost(child) == cost(parent) + edge, for every node: the rewire step propagates cost changes."""
    grid, res, off = greenhouse_grid()
    _, (xy, parent, c, n) = rrt_star(grid, res, off, (-0.9, 0.75), (0.3, -0.6), 1500, 0.2, 0.05,
                                     np.random.default_rng(7))
    for k in range(1, n):
        p = parent[k]
        assert c[k] == pytest.approx(c[p] + math.dist(xy[p], xy[k]), abs=1e-9)


def test_rrt_star_does_not_connect_to_a_goal_behind_a_wall():
    grid = np.zeros((60, 60), dtype=np.uint8)
    grid[30:32, :] = 1                                   # wall across the map at x = 0..0.1
    path, _ = rrt_star(grid, 0.05, 1.5, (-0.6, 0.0), (0.12, 0.0), 1500, 0.2, 0.05,
                       np.random.default_rng(0))
    assert path is None


def test_rrt_star_path_improves_with_more_iterations():
    grid, res, off = greenhouse_grid()
    lengths = {}
    for it in (500, 4000):
        ls = []
        for seed in range(4):
            p, _ = rrt_star(grid, res, off, (-0.9, 0.75), (0.3, -0.6), it, 0.2, 0.05,
                            np.random.default_rng(seed))
            if p:
                ls.append(sum(math.dist(a, b) for a, b in zip(p, p[1:])))
        lengths[it] = np.median(ls)
    assert lengths[4000] < lengths[500]
