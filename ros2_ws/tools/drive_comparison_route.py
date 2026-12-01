#!/usr/bin/env python3
"""Drive a fixed open-loop route in an isolated Gazebo benchmark."""

import argparse
from math import pi
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock


class Driver(Node):
    def __init__(self, odometry):
        super().__init__('gazebo_comparison_route')
        self.sim = None
        self.odom_stamp = None
        self.map_ready = False
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.create_subscription(Odometry, odometry, self.on_odom, 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/rtabmap/map', self.on_map, qos)
        self.commands = self.create_publisher(Twist, '/cmd_vel', 10)

    def on_clock(self, message):
        self.sim = message.clock.sec + message.clock.nanosec * 1e-9

    def on_odom(self, message):
        self.odom_stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def on_map(self, message):
        self.map_ready = bool(message.data)

    def drive(self, elapsed, linear=0.0, angular=0.0):
        end = self.sim + elapsed
        deadline = time.monotonic() + max(30, elapsed * 15)
        command = Twist()
        command.linear.x, command.angular.z = linear, angular
        next_publish = self.sim
        while self.sim < end:
            if time.monotonic() >= deadline:
                raise TimeoutError('Simulation clock did not advance enough to finish the segment')
            if self.sim >= next_publish:
                self.commands.publish(command)
                next_publish = self.sim + 0.05
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self):
        deadline = time.monotonic() + 120
        while not (self.sim is not None and self.odom_stamp is not None
                   and 0 <= self.sim - self.odom_stamp < 0.5 and self.map_ready):
            if time.monotonic() >= deadline:
                raise TimeoutError('No fresh odometry and occupancy grid before route start')
            rclpy.spin_once(self, timeout_sec=0.1)
        self.drive(2.0)
        for _ in range(4):
            self.drive(8.0, linear=0.1)
            self.drive(1.5)
            self.drive(pi / 0.5, angular=0.25)
            self.drive(1.5)
        self.drive(8.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('odometry')
    args = parser.parse_args()
    rclpy.init()
    node = Driver(args.odometry)
    try:
        node.run()
    finally:
        node.commands.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
