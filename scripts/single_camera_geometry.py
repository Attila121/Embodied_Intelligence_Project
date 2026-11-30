"""Four-point camera steering on the floor plane.

With plane_width_m/plane_height_m measured (A->B and A->D), floor coordinates
are metres and the steering error is a real bearing. Without them the
rectangle maps to the unit square: a direction signal only.
"""

import json
import math
from pathlib import Path

import cv2
import numpy as np

from calibrate_floor import validate_corners
class CameraPlane:
    def __init__(self, data):
        self.corners = np.asarray(data['corners_abcd'], dtype=np.float32)
        validate_corners(self.corners)
        self.image_size = tuple(data['image_size'])
        self.roi_offset = tuple(data['roi_offset'])
        self.serial = str(data['camera_serial'])
        if len(self.image_size) != 2 or any(v <= 0 for v in self.image_size):
            raise ValueError('Invalid calibrated image size')
        if len(self.roi_offset) != 2 or any(v < 0 for v in self.roi_offset):
            raise ValueError('Invalid calibrated ROI offset')
        if not data.get('undistorted'):
            raise ValueError('Calibration must refer to the undistorted camera image')
        self.matrix = np.asarray(data['camera_matrix'], dtype=float)
        self.distortion = np.asarray(data['distortion'], dtype=float).reshape(-1)
        if (self.matrix.shape != (3, 3) or not np.isfinite(self.matrix).all()
                or self.matrix[0, 0] <= 0 or self.matrix[1, 1] <= 0
                or not 4 <= self.distortion.size <= 14
                or not np.isfinite(self.distortion).all()):
            raise ValueError('Invalid camera intrinsics')
        width, height = data.get('plane_width_m'), data.get('plane_height_m')
        self.metric = all(isinstance(v, (int, float)) and math.isfinite(v) and v > 0
                          for v in (width, height))
        if not self.metric:
            width = height = 1.0
        destination = np.array([[0, 0], [width, 0], [width, height], [0, height]],
                               dtype=np.float32)
        self.homography = cv2.getPerspectiveTransform(self.corners, destination)
        self.inverse = np.linalg.inv(self.homography)
        self.maps = cv2.initUndistortRectifyMap(self.matrix, self.distortion, None,
                                               self.matrix, self.image_size, cv2.CV_16SC2)

    @classmethod
    def load(cls, path):
        return cls(json.loads(Path(path).read_text()))

    def validate_camera(self, serial, image_size, offset):
        if (str(serial) != self.serial or tuple(image_size) != self.image_size
                or tuple(offset) != self.roi_offset):
            raise ValueError('Camera serial, resolution or crop changed; recalibrate before following')

    def foot_pixel(self, keypoints, foot=None, min_confidence=0.3):
        """Owner's floor point: mean of the visible ankles, else the fallback pixel."""
        if keypoints is not None:
            points = np.asarray(keypoints, dtype=float)
            if points.shape == (17, 3):
                ankles = [p[:2] for p in points[[15, 16]]
                          if np.isfinite(p).all() and p[2] >= min_confidence]
                if ankles:
                    return np.mean(ankles, axis=0)
        if foot is not None and np.isfinite(np.asarray(foot, dtype=float)).all():
            return np.asarray(foot, dtype=float)
        return None

    def _floor_points(self, keypoints, green, red, foot=None):
        """Owner floor point, robot centre (sticker midpoint) and green->red heading, or None."""
        if green is None or red is None:
            return None
        owner_pixel = self.foot_pixel(keypoints, foot)
        if owner_pixel is None:
            return None
        pixels = np.array([owner_pixel, green, red], dtype=np.float32)
        if not np.isfinite(pixels).all():
            return None
        floor = cv2.perspectiveTransform(pixels.reshape(1, 3, 2), self.homography)[0]
        if not np.isfinite(floor).all():
            return None
        return floor[0], floor[1:].mean(axis=0), floor[2] - floor[1]

    def owner_distance(self, keypoints, green, red, foot=None):
        """Metres from the robot's sticker midpoint to the owner's feet; None if not metric."""
        if not self.metric:
            return None
        points = self._floor_points(keypoints, green, red, foot)
        if points is None:
            return None
        owner, robot, _ = points
        return float(np.linalg.norm(owner - robot))

    def steering_error(self, keypoints, green, red, reverse_heading=False, foot=None):
        """Heading-line error toward the owner's feet (no distance estimate).

        Uses one or both visible ankles; without any, `foot` (e.g. the bottom
        centre of the person's box). Points outside the taped rectangle are
        allowed: the homography extends beyond it, with lower accuracy.
        With a metric plane (self.metric) this is a physical bearing. Without
        it, the unit-square axis scales change the angular magnitude, so it is
        a steering signal only. Verify left/right and forward on hardware.
        """
        points = self._floor_points(keypoints, green, red, foot)
        if points is None:
            return None
        owner, robot, heading = points
        if reverse_heading:
            heading = -heading
        target = owner - robot
        if min(np.linalg.norm(heading), np.linalg.norm(target)) < 1e-5:
            return None
        cross = float(heading[0]*target[1] - heading[1]*target[0])
        dot = float(np.dot(heading, target))
        return math.atan2(cross, dot)
