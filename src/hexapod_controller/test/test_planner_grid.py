"""The planners' default map settings fit greenhouse.world. Needs rclpy (run in the container)."""
import importlib
import os
import sys

import pytest

rclpy = pytest.importorskip('rclpy')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

PLANNERS = {
    'astar_planner': 'GolemStrategicPlanner',
    'dijkstra_planner': 'GolemDijkstraPlanner',
    'dlite_planner': 'GolemDStarLitePlanner',
    'rrtstar_planner': 'GolemRRTStarVisual',
}
AISLE = 0.45                     # narrowest passage in greenhouse.world, m
INSIDE = (1.125, 1.425)          # greenhouse inside half-size, m


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.mark.parametrize('module', PLANNERS)
def test_default_grid_fits_the_greenhouse(module):
    node = getattr(importlib.import_module(module), PLANNERS[module])()
    try:
        # The inside faces of the walls, where the lidar hits them, are on the map.
        for x in (-INSIDE[0], INSIDE[0]):
            for y in (-INSIDE[1], INSIDE[1]):
                gx, gy = node.world_to_grid(x, y)
                assert 0 < gx < node.width - 1 and 0 < gy < node.width - 1
        # After inflating both walls of an aisle, at least two cells stay free for the robot centre.
        free = round(AISLE / node.res) - 2 * node.inflation_cells
        assert free >= 2
        # The goal cell holds the goal point.
        gx, gy = node.world_to_grid(*node.target)
        assert abs(gx * node.res - node.offset - node.target[0]) <= node.res
        assert abs(gy * node.res - node.offset - node.target[1]) <= node.res
        # Arriving counts only inside the goal aisle.
        assert node.goal_tolerance < AISLE / 2
    finally:
        node.destroy_node()
