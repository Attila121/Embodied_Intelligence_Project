"""Coordinate contract end to end: camera pixels -> publisher values -> bridge room frame.

A synthetic perspective camera looks at the floor rectangle (physical corners A, B, C, D).
Each publisher fits its homography from clicks on those corners, in its documented
click order, and publishes in its native orientation. The bridge must then return the
physical room coordinates, and the owner position relative to the robot.
"""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None

from rig_geometry import RigGeometry, RigState

if np is not None:
    import owner_identity as oi
    import rig_plane

W, H = 3.40, 2.30  # a "measured" rectangle different from the defaults


def camera_view(rotation_deg, tilt):
    """Room metres -> pixels for an oblique camera looking DOWN at the floor.

    Seen from above, room +y points up the image, i.e. towards smaller pixel rows, so
    the scale has a negative y factor. (A positive one would be a mirrored camera looking
    up from under the floor, which rig_plane.check_corner_clicks rightly refuses.)
    """
    a = math.radians(rotation_deg)
    rot = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    scale = np.array([[420.0, 0, 1250], [0, -410.0, 1180], [0, 0, 1]])
    persp = np.array([[1, 0, 0], [0, 1, 0], [tilt, 0.05, 1]])
    return scale @ persp @ rot


def to_pixels(view, room_points):
    return rig_plane.apply_homography(view, room_points)


ROOM_CORNERS = {"A": (0, 0), "B": (W, 0), "C": (W, H), "D": (0, H)}
CLICKS = {"human": "DCAB", "robot": "ABCD"}  # TL,TR,BL,BR = D,C,A,B ; BL,BR,TR,TL = A,B,C,D


@unittest.skipIf(np is None, "numpy required")
class ContractTests(unittest.TestCase):
    def setUp(self):
        # The human camera sees the room rotated 180 degrees relative to the robot camera.
        self.views = {"human": camera_view(180, 0.08), "robot": camera_view(0, -0.06)}
        self.H = {}
        for cam, order in CLICKS.items():
            clicks = to_pixels(self.views[cam], [ROOM_CORNERS[c] for c in order])
            self.H[cam] = rig_plane.plane_homography(cam, clicks, W, H)
        self.geometry = RigGeometry(plane_width_m=W, plane_height_m=H)

    def human_publish(self, room_xy, facing_rad):
        """What the human publisher sends for a person standing at room_xy."""
        x, y = room_xy
        half = 0.10  # ankles 0.2 m apart, perpendicular to the facing direction
        side = (math.sin(facing_rad), -math.cos(facing_rad))  # left-to-right ankle direction
        left = (x - half * side[0], y - half * side[1])
        right = (x + half * side[0], y + half * side[1])
        kps = np.full((17, 2), np.nan)
        kps[oi.LEFT_ANKLE], kps[oi.RIGHT_ANKLE] = to_pixels(self.views["human"], [left, right])
        return oi.ground_pose_from_ankles(kps, self.H["human"])

    def robot_publish(self, room_xy):
        px = to_pixels(self.views["robot"], [room_xy])
        x, y = rig_plane.apply_homography(self.H["robot"], px)[0]
        return float(x), float(y)

    def test_human_position_reaches_the_room_frame(self):
        for room in ((1.0, 0.5), (2.9, 1.8), (0.05, 2.25), (3.35, 0.05)):
            with self.subTest(room=room):
                pose = self.human_publish(room, 0.0)
                result = self.geometry.human_to_room(pose)
                self.assertIsNotNone(result)  # edge positions are kept
                self.assertAlmostEqual(result[0], room[0], places=6)
                self.assertAlmostEqual(result[1], room[1], places=6)

    def test_human_heading_reaches_the_room_frame(self):
        for facing in (0.0, math.pi / 2, -2.0, 3.0):
            with self.subTest(facing=facing):
                theta = self.geometry.human_to_room(self.human_publish((1.5, 1.0), facing))[2]
                self.assertAlmostEqual(math.remainder(theta - facing, 2 * math.pi), 0.0, places=5)

    def test_robot_position_reaches_the_room_frame(self):
        for room in ((0.4, 0.3), (3.0, 2.0)):
            x, y = self.robot_publish(room)
            result = self.geometry.robot_to_room((x, y, 0.0))
            self.assertAlmostEqual(result[0], room[0], places=6)
            self.assertAlmostEqual(result[1], room[1], places=6)

    def test_owner_relative_to_robot(self):
        state = RigState(self.geometry, clock=lambda: 10.0)
        rx, ry = self.robot_publish((1.0, 1.0))
        self.assertTrue(state.receive_robot((rx, ry, math.pi / 2)))  # robot faces room +y
        self.assertTrue(state.receive_owner(self.human_publish((1.0, 2.2), 0.0)))
        forward, left = state.relative_position()
        self.assertAlmostEqual(forward, 1.2, places=6)
        self.assertAlmostEqual(left, 0.0, places=6)

    def test_missing_owner_sentinel_invalidates(self):
        state = RigState(self.geometry, clock=lambda: 10.0)
        state.receive_robot((*self.robot_publish((1.0, 1.0)), 0.0))
        state.receive_owner(self.human_publish((2.0, 1.0), 0.0))
        self.assertIsNotNone(state.relative_position())
        self.assertFalse(state.receive_owner((9999.0, 9999.0, 0.0)))
        self.assertIsNone(state.relative_position())

    def test_far_outside_the_field_is_rejected_by_the_bridge_only(self):
        pose = self.human_publish((W + 0.5, 1.0), 0.0)
        self.assertIsNotNone(pose)  # the publisher reports it
        self.assertIsNone(self.geometry.human_to_room(pose))  # the bridge drops it


@unittest.skipIf(np is None, "numpy required")
class PlaneTests(unittest.TestCase):
    def test_homography_matches_opencv_when_available(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("OpenCV not installed")
        src = np.array([[10, 20], [600, 35], [40, 470], [620, 450]], dtype=np.float32)
        dst = rig_plane.corner_targets("human", 3.6, 2.25).astype(np.float32)
        ours = rig_plane.fit_homography(src, dst)
        theirs, _ = cv2.findHomography(src, dst)
        probe = np.array([[300, 200], [55, 400]], dtype=np.float32)
        np.testing.assert_allclose(rig_plane.apply_homography(ours, probe),
                                   cv2.perspectiveTransform(probe.reshape(-1, 1, 2), theirs).reshape(-1, 2),
                                   atol=1e-6)

    def test_wrong_click_orders_from_a_real_run_are_refused(self):
        """The human clicks went around (BL, TL, TR, BR) instead of the Z; the robot
        clicks went right-to-left. Both produced nonsense positions before this check."""
        human_around = [[292, 1178], [420, 32], [1592, 46], [1672, 1058]]
        with self.assertRaisesRegex(ValueError, "crossed"):
            rig_plane.plane_homography("human", human_around, 3.6, 2.25)
        robot_mirrored = [[383, 284], [276, 275], [282, 65], [447, 76]]
        with self.assertRaisesRegex(ValueError, "mirrored"):
            rig_plane.plane_homography("robot", robot_mirrored, 3.6, 2.25)

    def test_correct_orders_are_accepted_for_any_camera_rotation(self):
        human_z = [[420, 32], [1592, 46], [292, 1178], [1672, 1058]]  # TL, TR, BL, BR
        rig_plane.plane_homography("human", human_z, 3.6, 2.25)
        robot_around = [[276, 284], [383, 275], [447, 76], [282, 65]]  # BL, BR, TR, TL
        rig_plane.plane_homography("robot", robot_around, 3.6, 2.25)
        # The same physical corners seen by a camera rotated 90 degrees.
        a, b, c, d = (100, 100), (100, 400), (500, 400), (500, 100)
        rig_plane.plane_homography("robot", [a, b, c, d], 3.6, 2.25)

    def test_degenerate_clicks_rejected(self):
        with self.assertRaises(ValueError):
            rig_plane.plane_homography("human", [[0, 0], [1, 1], [2, 2], [3, 3]], 3.6, 2.25)
        with self.assertRaises(ValueError):
            rig_plane.plane_homography("human", [[0, 0], [1, 1], [2, 2]], 3.6, 2.25)

    def test_plane_from_env(self):
        self.assertEqual(rig_plane.plane_from_env({}), (3.60, 2.25))
        self.assertEqual(rig_plane.plane_from_env({"PLANE_WIDTH_M": "3.4", "PLANE_HEIGHT_M": "2.3"}), (3.4, 2.3))
        for bad in ({"PLANE_WIDTH_M": "0"}, {"PLANE_HEIGHT_M": "x"}, {"PLANE_WIDTH_M": "nan"}):
            with self.assertRaises(RuntimeError):
                rig_plane.plane_from_env(bad)


if __name__ == "__main__":
    unittest.main()
