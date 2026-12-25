"""Planners drive to the goal, log one row per mission and count travelled distance despite odom noise.

Calls the node's callbacks directly (no Gazebo, no executor). Needs rclpy (run in the container).
"""
import csv
import importlib
import math
import os
import random
import sys

import pytest

rclpy = pytest.importorskip('rclpy')
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402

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


def odom(x, y, yaw):
    m = Odometry()
    m.header.frame_id, m.child_frame_id = 'world', 'base_footprint'
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return m


def empty_scan():
    s = LaserScan()
    s.angle_min, s.angle_increment = -math.pi, 2 * math.pi / 360
    s.ranges = [float('inf')] * 360
    return s


def make(module):
    node = getattr(importlib.import_module(module), PLANNERS[module])()
    node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, False)])   # no /clock here
    return node


@pytest.mark.parametrize('module', PLANNERS)
def test_mission_row_written_once_on_arrival(module, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv('ROSPIDER_USER', 'test')
    node = make(module)
    sent = []
    node.cmd_pub.publish = sent.append
    rnd = random.Random(0)
    try:
        gx, gy = node.target
        y = gy + 1.2
        node.odom_cb(odom(gx, y, -math.pi / 2))
        node.scan_cb(empty_scan())
        node.plan_tick()                                  # first plan: needs pose and scan
        assert node.path is not None
        # Walk straight down to the goal, odom noisy as in the sim; the drive keeps commanding forward.
        while y > gy - 0.2 and not node.goal_reached:
            node.odom_cb(odom(gx + rnd.gauss(0, ODOM_NOISE), y + rnd.gauss(0, ODOM_NOISE), -math.pi / 2))
            node.scan_cb(empty_scan())
            y -= STEP
        assert node.goal_reached
        assert sum(t.linear.x > 0 for t in sent) > 0.8 * len(sent)
        assert sent[-1].linear.x == 0.0 and sent[-1].angular.z == 0.0

        # Odometer counts from the first plan; the goal counts as reached goal_tolerance before the goal.
        assert node.gercek_gidilen_yol == pytest.approx(1.2 - node.goal_tolerance, rel=0.1)

        with open('gorev_test.csv') as f:
            rows = list(csv.DictReader(f))
        assert len(rows) == 1
        row = rows[0]
        assert row['Deneme_ID'] == node.run_id
        assert row['Algoritma'] == node.algorithm
        assert row['Basari'] == '1'
        assert float(row['Hedef_X']) == gx and float(row['Hedef_Y']) == gy
        assert int(row['Yeniden_Planlama']) == len(node.plan_times_ms) >= 1

        with open('planlama_test.csv') as f:
            plans = list(csv.DictReader(f))
        assert len(plans) == len(node.plan_times_ms)
        assert all(p['Deneme_ID'] == node.run_id for p in plans)
    finally:
        node.destroy_node()
