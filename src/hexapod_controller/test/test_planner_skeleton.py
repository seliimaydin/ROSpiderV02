"""planner_base safety and map behaviour, on the A* node. No Gazebo; needs rclpy (run in the container)."""
import math
import os
import sys

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.parameter import Parameter  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from astar_planner import GolemStrategicPlanner  # noqa: E402

INF = float('inf')


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    n = GolemStrategicPlanner()
    n.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, False)])
    n.sent = []
    n.cmd_pub.publish = n.sent.append
    yield n
    n.destroy_node()


def rays(node, origin, angles, ranges):
    node.integrate_rays(origin, np.asarray(angles, float), np.asarray(ranges, float))
    node.last_scan_time = node.now()


def stopped(twist):
    return twist.linear.x == 0.0 and twist.angular.z == 0.0


def test_cell_centres_round_trip(node):
    for x, y in ((0.3, -0.6), (-1.1, 1.4), (0.0, 0.0)):
        cx, cy = node.grid_to_world(*node.world_to_grid(x, y))
        assert abs(cx - x) <= node.res / 2 + 1e-9 and abs(cy - y) <= node.res / 2 + 1e-9


def test_hit_marks_and_later_ray_clears(node):
    rays(node, (0.0, 0.0), [0.0], [0.5])
    gx, gy = node.world_to_grid(0.5, 0.0)
    assert node.hits[gx, gy] and node.grid[gx, gy] == 1
    assert node.grid[node.world_to_grid(0.5 + 0.15, 0.0)] == 1           # inflated by 0.15 m
    rays(node, (0.0, 0.0), [0.0], [1.0])                                  # obstacle gone: ray passes
    assert not node.hits[gx, gy]
    assert node.grid[gx, gy] == 0


def test_hits_outside_the_map_are_dropped(node):
    rays(node, (1.0, 0.0), [0.0], [3.0])                                  # hit at x = 4 m, map edge 1.5 m
    assert not node.hits.any()


def test_no_return_clears_up_to_view_distance_and_nan_is_ignored(node):
    node.hits[node.world_to_grid(1.0, 0.0)] = True
    rays(node, (0.0, 0.0), [0.0, math.pi / 2], [INF, float('nan')])
    assert not node.hits.any()


def test_waits_for_a_scan_before_planning(node):
    node.on_pose(0.0, 0.0, 0.0)
    node.plan_tick()
    assert node.mission_start_time is None and node.path is None
    assert stopped(node.sent[-1])


def test_stops_when_the_scan_is_stale(node):
    node.on_pose(-0.9, 0.75, -math.pi / 2)
    rays(node, (-0.9, 0.75), [0.0], [INF])
    node.plan_tick()
    assert node.path is not None
    node.last_scan_time = node.now() - 2 * node.sensor_timeout
    node.on_pose(-0.9, 0.75, -math.pi / 2)
    assert stopped(node.sent[-1])


def test_stops_when_no_path_exists(node):
    gx, gy = node.world_to_grid(*node.target)
    node.hits[gx - 8:gx + 9, gy - 8:gy + 9] = True                       # goal walled in
    node.hits[gx - 6:gx + 7, gy - 6:gy + 7] = False
    node.grid = __import__('planner_base').inflate(node.hits, node.inflation_cells).astype(np.uint8)
    node.on_pose(-0.9, 0.75, -math.pi / 2)
    node.last_scan_time = node.now()
    node.plan_tick()
    assert node.path is None
    node.on_pose(-0.9, 0.75, -math.pi / 2)
    assert stopped(node.sent[-1])


def test_plans_from_inside_the_inflation_next_to_a_wall(node):
    node.on_pose(-0.9, 0.75, -math.pi / 2)
    rays(node, (-0.9, 0.75), [math.pi], [0.12])                           # wall 0.12 m behind, < inflation
    assert node.grid[node.world_to_grid(-0.9, 0.75)] == 1
    node.plan_tick()
    assert node.path is not None


def test_new_obstacle_on_the_path(node):
    node.on_pose(-0.9, 0.75, -math.pi / 2)
    rays(node, (-0.9, 0.75), [0.0], [INF])
    node.plan_tick()
    pts, cum, _ = node.path
    node.replan_requested = False
    # Far ahead on the path: ask for a new plan but keep walking.
    k = int(np.searchsorted(cum, 1.0))
    far = node.world_to_grid(*pts[k])
    node.grid = node.grid.copy()
    node.grid[far] = 1
    node.on_pose(-0.9, 0.75, -math.pi / 2)
    assert node.replan_requested and not stopped(node.sent[-1])
    # Right in front: stop until the new plan arrives.
    k = int(np.searchsorted(cum, 0.3))
    node.grid[node.world_to_grid(*pts[k])] = 1
    node.on_pose(-0.9, 0.75, -math.pi / 2)
    assert stopped(node.sent[-1])


def test_progress_on_the_path_never_goes_back(node):
    node.on_pose(-0.9, 0.75, -math.pi / 2)
    rays(node, (-0.9, 0.75), [0.0], [INF])
    node.plan_tick()
    pts, _, _ = node.path
    mid = pts[len(pts) // 2]
    node.on_pose(mid[0], mid[1], 0.0)
    p = node._progress
    node.on_pose(-0.9, 0.75, 0.0)                                         # odom jumps back to the start
    assert node._progress >= p


def test_path_planned_next_to_a_wall_is_not_reported_blocked(node):
    """Regression: right after planning from inside an obstacle's inflation, the path must not count as blocked.

    The cells the plan was allowed to cross (the robot's own inflated surroundings) are not new obstacles.
    An earlier version measured the robot's surroundings differently when planning and when checking, and
    stopped the robot in a replan loop next to the beds.
    """
    from test_planner_cores import greenhouse_grid
    grid, res, off = greenhouse_grid()
    node.grid = grid.copy()
    rng = np.random.default_rng(0)
    inflated = np.argwhere(grid == 1)
    planned = 0
    while planned < 100:
        cx, cy = inflated[rng.integers(len(inflated))]
        x, y = (cx + rng.random()) * res - off, (cy + rng.random()) * res - off
        if not (-1.0 < x < 1.0 and -1.3 < y < 1.3):
            continue                                                       # not next to the outer walls
        node.path, node.last_plan_time = None, None
        node.on_pose(x, y, 0.0)
        node.last_scan_time = node.now()
        node.plan_tick()
        if node.path is None:
            continue
        planned += 1
        node.replan_requested = False
        node.on_pose(x, y, 0.0)
        assert not node.replan_requested, (x, y)


def test_no_mission_when_started_at_the_goal(node, tmp_path):
    # Robot left at the goal by the previous planner (it stops just inside goal_tolerance; odom noise 1 cm)
    rays(node, (0.0, 0.0), [0.0], [INF])
    for d in (0.099, 0.112, 0.085, 0.108, 0.095):
        node.on_pose(node.target[0] + d, node.target[1], 0.0)
        node.plan_tick()
    assert node.mission_start_time is None and not node.goal_reached
    assert all(stopped(t) for t in node.sent)
    assert not list(tmp_path.glob('gorev_*.csv'))


def test_grazing_rays_do_not_erase_a_well_seen_obstacle(node):
    # The robot turns away from a box: rays pass through the edge cell but no longer hit it
    cell = node.world_to_grid(0.5, 0.0)
    for _ in range(100):
        rays(node, (0.0, 0.0), [0.0], [0.5])
    for _ in range(10):
        rays(node, (0.0, 0.0), [0.0], [1.0])
    assert node.hits[cell] and node.grid[cell] == 1
    for _ in range(node.forget_scans):                                    # really gone: forgotten in the end
        rays(node, (0.0, 0.0), [0.0], [1.0])
    assert not node.hits[cell] and node.grid[cell] == 0
