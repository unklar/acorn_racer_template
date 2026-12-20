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


if __name__ == "__main__":
    unittest.main()
