#!/usr/bin/env python3
"""ROS shell around gait_core: /cmd_vel in, joint trajectories out, at 50 Hz.

In simulation this node stands in for the gait that will run on the robot's
microcontroller, so it does only what that firmware will do: read the latest
velocity command, stop when commands stop coming, and step the gait at a fixed rate.
Gait parameters are ROS parameters, e.g.:
    python3 walker.py --ros-args -p period:=1.0 -p step_height:=0.025
"""
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist

import gait_core

RATE_HZ = 50
CMD_TIMEOUT_S = 0.3  # no /cmd_vel for this long -> treat as stop


class HexapodAutonomousWalker(Node):

    def __init__(self):
        super().__init__('autonomous_walker')
        self.params = {k: self.declare_parameter(k, v).value
                       for k, v in gait_core.DEFAULT_PARAMS.items()}
        self.gait = gait_core.new_gait_state(self.params)
        self.cmd = (0.0, 0.0, 0.0)
        self.last_cmd_time = None

        # Joint order of phantomx_control.yaml: RF, LF, RM, LM, RR, LR; coxa, femur, tibia per leg
        self.joint_names = [f'{j}_joint_{leg}' for leg in gait_core.LEG_NAMES
                            for j in ('coxa', 'femur', 'tibia')]
        self.publisher_ = self.create_publisher(
            JointTrajectory, '/hexapod_joint_group_controller/joint_trajectory', 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.create_timer(1.0 / RATE_HZ, self.tick)

        v_max, w_max = gait_core.max_speeds(self.params)
        self.get_logger().info(
            f'Gait {self.params}; top speed {v_max:.3f} m/s, {w_max:.2f} rad/s')

    def cmd_vel_callback(self, msg):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

    def tick(self):
        cmd = self.cmd
        if self.last_cmd_time is None or \
                (self.get_clock().now() - self.last_cmd_time).nanoseconds > CMD_TIMEOUT_S * 1e9:
            cmd = (0.0, 0.0, 0.0)

        angles = gait_core.gait_step(self.gait, *cmd, 1.0 / RATE_HZ, self.params)

        msg = JointTrajectory()
        msg.joint_names = self.joint_names
        msg.points = [JointTrajectoryPoint(
            positions=angles, time_from_start=Duration(nanosec=int(1e9 / RATE_HZ)))]
        self.publisher_.publish(msg)


def main():
    rclpy.init()
    node = HexapodAutonomousWalker()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # ros2 launch repeats Ctrl+C while we clean up
        node.destroy_node()
        if rclpy.ok():                                 # Ctrl+C may have shut the context down already
            rclpy.shutdown()


if __name__ == '__main__':
    main()
