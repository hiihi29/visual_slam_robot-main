#!/usr/bin/env python3
"""Assign measurement uncertainty to wheel, inertial and optional visual velocity data."""

import math

import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class InertialOdometryInputs(Node):
    def __init__(self):
        super().__init__('inertial_odometry_inputs')
        self.wheel = self.create_publisher(TwistWithCovarianceStamped, '/wheel/twist', 10)
        self.imu = self.create_publisher(Imu, '/imu/data', 10)
        self.create_subscription(Odometry, '/wheel/odometry', self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data_raw', self.on_imu, qos_profile_sensor_data)
        if self.declare_parameter('include_vo', False).value:
            self.visual = self.create_publisher(TwistWithCovarianceStamped, '/vo/twist', 10)
            self.create_subscription(Odometry, '/vo/odom', self.on_visual, qos_profile_sensor_data)

    def on_wheel(self, odometry):
        # Odometry twist is expressed in the child frame, unlike its pose.
        message = TwistWithCovarianceStamped()
        message.header.stamp = odometry.header.stamp
        message.header.frame_id = odometry.child_frame_id
        message.twist = odometry.twist
        # Forward speed, lateral zero-velocity constraint and wheel yaw rate.
        # Conservative variances account for slip and discretization.
        message.twist.covariance[0] = 0.02**2
        message.twist.covariance[7] = 0.03**2
        message.twist.covariance[35] = 0.05**2
        self.wheel.publish(message)

    def on_visual(self, odometry):
        # RTAB-Map marks failed registration or missing velocity with a
        # sentinel covariance and emits a zero quaternion on tracking loss.
        if odometry.child_frame_id != 'base_footprint':
            return
        attitude = odometry.pose.pose.orientation
        norm_squared = sum(value**2 for value in (attitude.x, attitude.y, attitude.z, attitude.w))
        twist = odometry.twist.twist
        variance_x = odometry.twist.covariance[0]
        variance_yaw = odometry.twist.covariance[35]
        if (not 0.95 < norm_squared < 1.05
                or not all(math.isfinite(value) for value in (twist.linear.x, twist.angular.z))
                or not all(0 < value < 9999 for value in (variance_x, variance_yaw))):
            return

        message = TwistWithCovarianceStamped()
        message.header.stamp = odometry.header.stamp
        message.header.frame_id = odometry.child_frame_id
        message.twist.twist.linear.x = twist.linear.x
        message.twist.twist.angular.z = twist.angular.z
        # Conservative initial floors. The D435i gyro still has the strongest
        # yaw-rate measurement in this simulation.
        message.twist.covariance[0] = max(variance_x, 0.03**2)
        message.twist.covariance[35] = max(variance_yaw, 0.04**2)
        self.visual.publish(message)

    def on_imu(self, message):
        # Expose the gyro and accelerometer with their simulation noise. The raw
        # Gazebo orientation is not a measurement from a physical gyro/accel.
        message.orientation_covariance[0] = -1.0
        for index in (0, 4, 8):
            message.angular_velocity_covariance[index] = 0.002**2 + 0.0003**2
            message.linear_acceleration_covariance[index] = 0.03**2 + 0.005**2
        self.imu.publish(message)


def main():
    rclpy.init()
    node = InertialOdometryInputs()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
