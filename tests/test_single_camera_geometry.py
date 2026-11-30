"""Steering geometry tests with the saved floor calibration (needs numpy and OpenCV)."""

import json
import math
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from single_camera_geometry import CameraPlane


class SteeringErrorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        data = json.loads((ROOT / "rig/assets/human/floor.json").read_text())
        cls.plane = CameraPlane(data)

    def pixel(self, x, y):
        """Normalized floor point -> undistorted image pixel."""
        point = np.array([[[x, y]]], dtype=np.float32)
        return tuple(cv2.perspectiveTransform(point, self.plane.inverse)[0, 0])

    def keypoints(self, left=None, right=None):
        points = np.zeros((17, 3))
        for index, floor in ((15, left), (16, right)):
            if floor is not None:
                points[index] = (*self.pixel(*floor), 0.9)
        return points

    def robot(self):
        # Robot in the middle of the rectangle, facing +y (green rear, red front).
        return self.pixel(0.5, 0.4), self.pixel(0.5, 0.5)

    def test_owner_straight_ahead_gives_zero_error(self):
        green, red = self.robot()
        error = self.plane.steering_error(self.keypoints((0.49, 0.9), (0.51, 0.9)), green, red)
        self.assertAlmostEqual(error, 0.0, places=2)

    def test_owner_to_the_side_gives_signed_error(self):
        green, red = self.robot()
        right = self.plane.steering_error(self.keypoints((0.9, 0.5), (0.9, 0.5)), green, red)
        left = self.plane.steering_error(self.keypoints((0.1, 0.5), (0.1, 0.5)), green, red)
        self.assertGreater(abs(right), 0.5)
        self.assertAlmostEqual(right, -left, places=2)

    def test_one_visible_ankle_is_enough(self):
        green, red = self.robot()
        error = self.plane.steering_error(self.keypoints(left=(0.5, 0.9)), green, red)
        self.assertAlmostEqual(error, 0.0, places=2)

    def test_box_bottom_is_used_when_no_ankle_is_visible(self):
        green, red = self.robot()
        error = self.plane.steering_error(self.keypoints(), green, red,
                                          foot=self.pixel(0.5, 0.9))
        self.assertAlmostEqual(error, 0.0, places=2)
        self.assertIsNone(self.plane.steering_error(self.keypoints(), green, red))

    def test_owner_outside_taped_rectangle_is_allowed(self):
        green, red = self.robot()
        error = self.plane.steering_error(self.keypoints((0.5, 1.4), (0.5, 1.4)), green, red)
        self.assertIsNotNone(error)
        self.assertAlmostEqual(error, 0.0, places=2)

    def test_missing_robot_stickers_give_no_error(self):
        points = self.keypoints((0.5, 0.9), (0.5, 0.9))
        green, red = self.robot()
        self.assertIsNone(self.plane.steering_error(points, None, red))
        self.assertIsNone(self.plane.steering_error(points, green, None))

    def test_reverse_heading_flips_direction(self):
        green, red = self.robot()
        error = self.plane.steering_error(self.keypoints((0.5, 0.9), (0.5, 0.9)),
                                          green, red, reverse_heading=True)
        self.assertAlmostEqual(abs(error), math.pi, places=2)


class MetricPlaneTests(unittest.TestCase):
    """With the measured rectangle, floor coordinates are metres and the error a bearing."""

    @classmethod
    def setUpClass(cls):
        cls.data = json.loads((ROOT / "rig/assets/human/floor.json").read_text())
        cls.plane = CameraPlane(dict(cls.data, plane_width_m=4.0, plane_height_m=2.0))

    def pixel(self, x, y):
        point = np.array([[[x, y]]], dtype=np.float32)
        return tuple(cv2.perspectiveTransform(point, self.plane.inverse)[0, 0])

    def test_saved_calibration_without_size_is_normalized(self):
        plane = CameraPlane(self.data)
        self.assertFalse(plane.metric)
        corner_c = np.asarray(plane.corners[2], dtype=np.float32).reshape(1, 1, 2)
        np.testing.assert_allclose(cv2.perspectiveTransform(corner_c, plane.homography)[0, 0],
                                   (1.0, 1.0), atol=1e-4)

    def test_measured_size_maps_corners_to_metres(self):
        self.assertTrue(self.plane.metric)
        corner_c = np.asarray(self.plane.corners[2], dtype=np.float32).reshape(1, 1, 2)
        np.testing.assert_allclose(cv2.perspectiveTransform(corner_c, self.plane.homography)[0, 0],
                                   (4.0, 2.0), atol=1e-3)

    def test_metric_bearing_is_a_real_angle(self):
        green, red = self.pixel(1.0, 0.5), self.pixel(1.0, 1.0)  # robot at (1, 0.75) facing +y
        points = np.zeros((17, 3))
        points[15] = points[16] = (*self.pixel(2.0, 1.75), 0.9)  # 1 m ahead, 1 m to the side
        error = self.plane.steering_error(points, green, red)
        self.assertAlmostEqual(error, -math.pi / 4, places=2)

    def test_owner_distance_in_metres(self):
        green, red = self.pixel(1.0, 0.5), self.pixel(1.0, 1.0)  # robot centre (1, 0.75)
        points = np.zeros((17, 3))
        points[15] = points[16] = (*self.pixel(2.0, 1.75), 0.9)
        self.assertAlmostEqual(self.plane.owner_distance(points, green, red), math.sqrt(2),
                               places=2)
        self.assertIsNone(self.plane.owner_distance(points, None, red))

    def test_owner_distance_needs_metric_plane(self):
        plane = CameraPlane(self.data)
        green, red = self.pixel(1.0, 0.5), self.pixel(1.0, 1.0)
        points = np.zeros((17, 3))
        points[15] = points[16] = (*self.pixel(2.0, 1.75), 0.9)
        self.assertIsNone(plane.owner_distance(points, green, red))

    def test_partial_or_invalid_size_stays_normalized(self):
        for width, height in ((4.0, None), (None, None), (0.0, 2.0), (-1.0, 2.0)):
            with self.subTest(width=width, height=height):
                plane = CameraPlane(dict(self.data, plane_width_m=width, plane_height_m=height))
                self.assertFalse(plane.metric)


if __name__ == "__main__":
    unittest.main()
