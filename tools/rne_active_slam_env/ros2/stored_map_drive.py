#!/usr/bin/env python3
"""Drives Nav2 on a stored map (closed_loop.launch.py goals:=...).

Gives lidarslam_lifelong the robot's rough pose on ``/initialpose`` until it reports
``localized``, then sends the goals (map frame) to Nav2 one after another. Ends the run by
reporting ``exploration_done``, which sim_bridge.py waits for, and writes ``goals.json``.

  python3.12 stored_map_drive.py --ros-args -p initial_pose:=[8.0,18.0,-1.6] \
      -p goals:=[10.0,0.0,40.0,0.0] -p out_dir:=/tmp/run
"""

from __future__ import annotations

import json
import math
from pathlib import Path

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

SUCCEEDED = 4  # action_msgs/GoalStatus


class Drive(Node):
    """Localize, then visit the goals."""

    def __init__(self):
        super().__init__('stored_map_drive')
        self.initial = list(self.declare_parameter('initial_pose', [0.0, 0.0, 0.0]).value)
        flat = list(self.declare_parameter('goals', [0.0, 0.0]).value)
        self.goals = list(zip(flat[::2], flat[1::2]))
        # Visit the goals again and again until this many simulated seconds after locating.
        self.repeat = float(self.declare_parameter('repeat_seconds', 0.0).value)
        self.out = Path(self.declare_parameter('out_dir', '/tmp').value)
        self.status = ''
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/lidarslam_lifelong/status', self.on_status, latched)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 5)
        self.done = self.create_publisher(String, '/exploration_status', 10)
        self.navigate = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.active = self.create_client(GetState, '/bt_navigator/get_state')
        self.result: dict = {'initial_pose': self.initial, 'goals': []}

    def on_status(self, message: String) -> None:
        self.status = message.data

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, seconds: float) -> None:
        """Spin for simulated seconds."""
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def navigator_active(self) -> bool:
        if not self.active.wait_for_service(timeout_sec=1.0):
            return False
        future = self.active.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        return future.done() and future.result().current_state.label == 'active'

    def localize(self) -> None:
        while rclpy.ok() and self.now() == 0.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.wait(5.0)  # the odometry initializes standing still
        while rclpy.ok() and self.status != 'localized':
            message = PoseWithCovarianceStamped()
            message.header.frame_id = 'map'
            message.header.stamp = self.get_clock().now().to_msg()
            x, y, yaw = self.initial
            message.pose.pose.position.x, message.pose.pose.position.y = x, y
            message.pose.pose.orientation.z = math.sin(yaw / 2)
            message.pose.pose.orientation.w = math.cos(yaw / 2)
            self.pose.publish(message)
            self.wait(3.0)
        self.result['localized_at'] = self.now()
        while rclpy.ok() and not self.navigator_active():
            self.wait(0.5)

    def visit(self, x: float, y: float) -> None:
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.w = 1.0
        start = self.now()
        future = self.navigate.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        reached = False
        if handle.accepted:
            outcome = handle.get_result_async()
            rclpy.spin_until_future_complete(self, outcome)
            reached = outcome.result().status == SUCCEEDED
        self.result['goals'].append({'goal': [x, y], 'accepted': handle.accepted,
                                     'reached': reached, 'at': self.now(),
                                     'seconds': round(self.now() - start, 1)})
        self.get_logger().info(f"goal {self.result['goals'][-1]}")

    def run(self) -> None:
        self.localize()
        self.navigate.wait_for_server()
        end = self.now() + self.repeat
        while rclpy.ok():
            for x, y in self.goals:
                self.visit(x, y)
            (self.out / 'goals.json').write_text(json.dumps(self.result, indent=1) + '\n',
                                                 encoding='utf-8')
            if self.now() >= end:
                break
        while rclpy.ok():  # until the bridge ends the launch
            self.done.publish(String(data='exploration_done'))
            self.wait(0.5)


def main() -> int:
    rclpy.init()
    node = Drive()
    try:
        node.run()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
