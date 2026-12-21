#!/usr/bin/env python3
"""Unit tests for the simple forward-looking freespace controller."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
import freespace_racer as fr


class FreespaceTest(unittest.TestCase):
    def test_sensor_points_are_leveled_to_robot_frame(self):
        pitch = math.radians(20.0)
        height = 0.49122
        # This ray hits the ground directly in front of the robot.
        distance = height / math.sin(pitch)
        point = np.array([[distance, 0.0, 0.0]])
        leveled = fr.points_to_robot_frame(point, pitch, height)
        self.assertAlmostEqual(leveled[0, 0], distance * math.cos(pitch), places=4)
        self.assertAlmostEqual(leveled[0, 1], 0.0, places=4)
        self.assertAlmostEqual(leveled[0, 2], 0.0, places=4)

    def test_open_space_drives_straight(self):
        linear, angular = fr.freespace_command(np.empty((0, 3)))
        self.assertAlmostEqual(linear, fr.DEFAULT_MAX_SPEED)
        self.assertAlmostEqual(angular, 0.0)

    def test_closer_left_obstacle_steers_right(self):
        points = np.array([
            [1.5, 1.5, 0.5],   # left obstacle, closer
            [1.5, -2.5, 0.5],  # right obstacle, farther
        ])
        linear, angular = fr.freespace_command(points)
        self.assertGreater(linear, 0.0)
        self.assertLess(angular, 0.0)

    def test_blocked_center_turns_toward_open_side(self):
        points = np.array([
            [0.5, 0.0, 0.5],   # obstacle directly ahead
            [1.0, -1.0, 0.5],  # right side also blocked
        ])
        linear, angular = fr.freespace_command(points)
        self.assertAlmostEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)

    def test_low_ground_points_are_ignored(self):
        points = np.array([[1.0, 0.0, 0.05]])
        linear, angular = fr.freespace_command(points)
        self.assertAlmostEqual(linear, fr.DEFAULT_MAX_SPEED)
        self.assertAlmostEqual(angular, 0.0)

    def test_sloped_ground_is_not_treated_as_obstacle(self):
        xs = np.arange(0.5, 5.1, 0.5)
        ys = np.arange(-2.0, 2.1, 0.5)
        xx, yy = np.meshgrid(xs, ys)
        ground = np.column_stack((
            xx.ravel(), yy.ravel(), 0.35 * xx.ravel() + 0.10 * yy.ravel()))
        linear, angular = fr.freespace_command(ground)
        self.assertAlmostEqual(linear, fr.DEFAULT_MAX_SPEED)
        self.assertAlmostEqual(angular, 0.0)

    def test_obstacle_on_slope_is_detected(self):
        xs = np.arange(0.5, 5.1, 0.5)
        ys = np.arange(-2.0, 2.1, 0.5)
        xx, yy = np.meshgrid(xs, ys)
        ground = np.column_stack((
            xx.ravel(), yy.ravel(), 0.35 * xx.ravel() + 0.10 * yy.ravel()))
        obstacle = np.array([[1.0, 0.0, 0.35 + 0.6]])
        points = np.vstack((ground, obstacle))
        linear, angular = fr.freespace_command(points)
        self.assertLess(linear, fr.DEFAULT_MAX_SPEED)

    def _corridor_points(self, left_y, right_y):
        xs = np.arange(0.5, 5.1, 0.5)
        ys = np.arange(-2.0, 2.1, 0.5)
        xx, yy = np.meshgrid(xs, ys)
        ground = np.column_stack((xx.ravel(), yy.ravel(), np.zeros(xx.size)))
        wall_x = np.arange(0.3, 5.1, 0.3)
        walls = np.vstack((
            np.column_stack((wall_x, np.full_like(wall_x, left_y),
                             np.full_like(wall_x, 0.5))),
            np.column_stack((wall_x, np.full_like(wall_x, right_y),
                             np.full_like(wall_x, 0.5))),
        ))
        return np.vstack((ground, walls))

    def test_narrow_corridor_drives_straight_between_plants(self):
        points = self._corridor_points(0.4, -0.4)
        linear, angular = fr.freespace_command(points)
        self.assertAlmostEqual(linear, fr.DEFAULT_MAX_SPEED)
        self.assertAlmostEqual(angular, 0.0, places=3)

    def test_offset_in_corridor_steers_back_gently(self):
        points = self._corridor_points(0.5, -0.32)
        linear, angular = fr.freespace_command(points)
        self.assertGreater(linear, 0.0)
        self.assertGreater(angular, 0.0)
        self.assertLess(angular, fr.DEFAULT_MAX_TURN_RATE)


if __name__ == "__main__":
    unittest.main()
