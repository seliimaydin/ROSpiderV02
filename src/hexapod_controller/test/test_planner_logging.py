"""Planners log one row per mission and count travelled distance despite odom noise. Needs rclpy (run in the container)."""
import csv
import importlib
import math
import os
import random
import sys

import pytest

rclpy = pytest.importorskip('rclpy')
from nav_msgs.msg import Odometry  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

PLANNERS = {
    'astar_planner': 'GolemStrategicPlanner',
    'dijkstra_planner': 'GolemDijkstraPlanner',
    'dlite_planner': 'GolemDStarLitePlanner',
    'rrtstar_planner': 'GolemRRTStarVisual',
}
ODOM_NOISE = 0.01    # gaussian_noise of gazebo_ros_p3d in hexapod_model.xacro, m
STEP = 0.075 / 50    # top walking speed / odom rate, m per message


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def odom(x, y):
    m = Odometry()
    m.pose.pose.position.x = x
    m.pose.pose.position.y = y
    m.pose.pose.orientation.w = 1.0
    return m


@pytest.mark.parametrize('module', PLANNERS)
def test_mission_row_written_once_on_arrival(module, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv('ROSPIDER_USER', 'test')
    node = getattr(importlib.import_module(module), PLANNERS[module])()
    rnd = random.Random(0)
    try:
        # Walk straight down to the goal and 0.2 m past it, odom noisy as in the sim.
        gx, gy = node.target
        start_y = gy + 1.2
        y = start_y
        while y > gy - 0.2:
            node.odom_cb(odom(gx + rnd.gauss(0, ODOM_NOISE), y + rnd.gauss(0, ODOM_NOISE)))
            y -= STEP
        assert node.goal_reached

        # The goal counts as reached goal_tolerance before the goal point.
        true_dist = start_y - gy - node.goal_tolerance
        assert node.gercek_gidilen_yol == pytest.approx(true_dist, rel=0.1)

        with open('gorev_test.csv') as f:
            rows = list(csv.DictReader(f))
        assert len(rows) == 1
        row = rows[0]
        assert row['Deneme_ID'] == node.run_id
        assert row['Basari'] == '1'
        assert float(row['Hedef_X']) == gx and float(row['Hedef_Y']) == gy
        assert int(row['Yeniden_Planlama']) == len(node.plan_times_ms) >= 1
        assert not math.isnan(float(row['Medyan_Planlama_ms']))

        with open('planlama_test.csv') as f:
            plans = list(csv.DictReader(f))
        assert len(plans) == len(node.plan_times_ms)
        assert all(p['Deneme_ID'] == node.run_id for p in plans)
    finally:
        node.destroy_node()
