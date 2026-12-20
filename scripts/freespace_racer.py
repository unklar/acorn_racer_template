#!/usr/bin/env python3
"""Very simple forward-looking freespace racer for the ACORN race track.

The Ouster point cloud is converted to the robot frame and split into three
forward sectors: left, center, and right.  The node drives forward while
steering away from the closer side obstacle, and slows or turns toward the
more open side when an obstacle appears in front.
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

DEFAULT_MAX_SPEED = 1.0
DEFAULT_MAX_TURN_RATE = 1.0
DEFAULT_MAX_RANGE = 5.0
DEFAULT_FOV_DEG = 65.0
DEFAULT_CENTER_ANGLE_DEG = 18.0
DEFAULT_MIN_HEIGHT = 0.25
DEFAULT_MAX_HEIGHT = 2.0
DEFAULT_SLOW_DISTANCE = 1.5
DEFAULT_STOP_DISTANCE = 0.6
DEFAULT_LIDAR_PITCH_DEG = 20.0
DEFAULT_LIDAR_HEIGHT = 0.49122


def points_to_robot_frame(sensor_points, pitch_rad, sensor_height):
    """Rotate pitched lidar points into a level robot frame (x forward, z up)."""
    if sensor_points.size == 0:
        return np.empty((0, 3))
    cos_p = math.cos(pitch_rad)
    sin_p = math.sin(pitch_rad)
    x = cos_p * sensor_points[:, 0] + sin_p * sensor_points[:, 2]
    y = sensor_points[:, 1]
    z = -sin_p * sensor_points[:, 0] + cos_p * sensor_points[:, 2] + sensor_height
    return np.column_stack((x, y, z))


def freespace_command(
    points,
    max_speed=DEFAULT_MAX_SPEED,
    max_turn_rate=DEFAULT_MAX_TURN_RATE,
    max_range=DEFAULT_MAX_RANGE,
    fov_deg=DEFAULT_FOV_DEG,
    center_angle_deg=DEFAULT_CENTER_ANGLE_DEG,
    min_height=DEFAULT_MIN_HEIGHT,
    max_height=DEFAULT_MAX_HEIGHT,
    slow_distance=DEFAULT_SLOW_DISTANCE,
    stop_distance=DEFAULT_STOP_DISTANCE,
):
    """Return (linear, angular) from obstacle points in the robot frame."""
    if points.size == 0:
        return max_speed, 0.0

    x = points[:, 0]
    y = points[:, 1]
    z = points[:, 2]
    distance = np.hypot(x, y)
    angle = np.degrees(np.arctan2(y, x))

    obstacles = (
        (x > 0.1)
        & (distance <= max_range)
        & (np.abs(angle) <= fov_deg)
        & (z >= min_height)
        & (z <= max_height)
    )
    if not np.any(obstacles):
        return max_speed, 0.0

    distances = distance[obstacles]
    angles = angle[obstacles]

    def nearest(angle_min, angle_max):
        in_sector = (angles >= angle_min) & (angles < angle_max)
        if not np.any(in_sector):
            return max_range
        return float(distances[in_sector].min())

    left = nearest(center_angle_deg, fov_deg)
    right = nearest(-fov_deg, -center_angle_deg)
    center = nearest(-center_angle_deg, center_angle_deg)

    if center <= stop_distance:
        linear = 0.0
    elif center >= slow_distance:
        linear = max_speed
    else:
        linear = max_speed * (center - stop_distance) / (slow_distance - stop_distance)

    if center < slow_distance:
        if left > right:
            angular = max_turn_rate
        elif right > left:
            angular = -max_turn_rate
        else:
            center_points = (
                (np.abs(angles) < center_angle_deg) & (distances <= max_range)
            )
            mean_y = float(np.mean(y[obstacles][center_points]))
            angular = -max_turn_rate if mean_y > 0.0 else max_turn_rate
    else:
        angular = max_turn_rate * (left - right) / max(left, right, 1e-6)
        angular = max(-max_turn_rate, min(max_turn_rate, angular))

    return float(linear), float(angular)


class FreespaceRacer(Node):
    def __init__(self):
        super().__init__("freespace_racer")

        self.max_speed = float(self.declare_parameter("max_speed", DEFAULT_MAX_SPEED).value)
        self.max_turn_rate = float(
            self.declare_parameter("max_turn_rate", DEFAULT_MAX_TURN_RATE).value)
        self.max_range = float(self.declare_parameter("max_range", DEFAULT_MAX_RANGE).value)
        self.fov_deg = float(self.declare_parameter("fov_deg", DEFAULT_FOV_DEG).value)
        self.center_angle_deg = float(
            self.declare_parameter("center_angle_deg", DEFAULT_CENTER_ANGLE_DEG).value)
        self.min_height = float(self.declare_parameter("min_height", DEFAULT_MIN_HEIGHT).value)
        self.max_height = float(self.declare_parameter("max_height", DEFAULT_MAX_HEIGHT).value)
        self.slow_distance = float(
            self.declare_parameter("slow_distance", DEFAULT_SLOW_DISTANCE).value)
        self.stop_distance = float(
            self.declare_parameter("stop_distance", DEFAULT_STOP_DISTANCE).value)
        pitch_deg = float(
            self.declare_parameter("lidar_pitch_deg", DEFAULT_LIDAR_PITCH_DEG).value)
        self.lidar_pitch = math.radians(pitch_deg)
        self.lidar_height = float(
            self.declare_parameter("lidar_height", DEFAULT_LIDAR_HEIGHT).value)

        self.command = Twist()
        self.command_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.cloud_sub = self.create_subscription(
            PointCloud2, "/ouster/points", self.cloud_callback, qos_profile_sensor_data)
        self.timer = self.create_timer(0.05, self.publish_command)

        self.get_logger().info(
            "Freespace racer started (max_speed=%.2f m/s, max_turn_rate=%.2f rad/s)"
            % (self.max_speed, self.max_turn_rate))

    def cloud_callback(self, msg):
        points = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))
        if points.size == 0:
            return
        points = points[np.isfinite(points).all(axis=1)]
        robot_points = points_to_robot_frame(points, self.lidar_pitch, self.lidar_height)
        linear, angular = freespace_command(
            robot_points,
            max_speed=self.max_speed,
            max_turn_rate=self.max_turn_rate,
            max_range=self.max_range,
            fov_deg=self.fov_deg,
            center_angle_deg=self.center_angle_deg,
            min_height=self.min_height,
            max_height=self.max_height,
            slow_distance=self.slow_distance,
            stop_distance=self.stop_distance,
        )
        self.command.linear.x = linear
        self.command.angular.z = angular

    def publish_command(self):
        self.command_pub.publish(self.command)


def main(args=None):
    rclpy.init(args=args)
    node = FreespaceRacer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.command.linear.x = 0.0
            node.command.angular.z = 0.0
            node.publish_command()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
