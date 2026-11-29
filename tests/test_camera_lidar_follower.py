"""Behavior tests for the real-robot follower: run after sourcing ROS Humble."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from camera_lidar_follower import DEFAULTS, decide, front_distance, policy_command
from sensor_msgs.msg import LaserScan

NAN = float("nan")


def lds02_scan(fill=NAN, count=360):
    """LDS-02 style scan: 0..2*pi, NaN where there is no return."""
    scan = LaserScan()
    scan.header.frame_id = "base_scan"
    scan.angle_min = 0.0
    scan.angle_increment = 2 * math.pi / count
    scan.range_min = 0.0
    scan.range_max = 8.0
    scan.ranges = [fill] * count
    return scan


def settings(**overrides):
    values = dict(DEFAULTS)
    values.update(overrides)
    return values


class FrontDistanceTests(unittest.TestCase):
    def test_rear_blind_sector_and_nan_gaps_are_ignored(self):
        scan = lds02_scan(fill=3.0)
        for index in range(150, 231):  # arm/base occlusion behind the robot
            scan.ranges[index] = NAN
        for index in (2, 3, 4, 357):  # scattered empty bins in front
            scan.ranges[index] = NAN
        scan.ranges[0] = 1.2
        self.assertAlmostEqual(front_distance(scan), 1.2)

    def test_front_sector_wraps_around_zero(self):
        scan = lds02_scan()
        scan.ranges[350] = 0.9  # -10 degrees
        self.assertAlmostEqual(front_distance(scan), 0.9)

    def test_rear_and_side_obstacles_do_not_count(self):
        scan = lds02_scan()
        scan.ranges[180] = 0.2
        scan.ranges[90] = 0.2
        scan.ranges[270] = 0.2
        self.assertIsNone(front_distance(scan))

    def test_self_returns_and_zero_readings_are_ignored(self):
        scan = lds02_scan()
        scan.ranges[0] = 0.0
        scan.ranges[1] = 0.05
        scan.ranges[2] = 2.0
        self.assertAlmostEqual(front_distance(scan), 2.0)

    def test_sector_width_is_configurable(self):
        scan = lds02_scan()
        scan.ranges[40] = 1.0
        self.assertIsNone(front_distance(scan, half_angle_deg=25))
        self.assertAlmostEqual(front_distance(scan, half_angle_deg=45), 1.0)


class PolicyTests(unittest.TestCase):
    def test_aligned_owner_far_away_drives_at_full_speed(self):
        linear, angular, _ = policy_command(0.0, 3.0)
        self.assertAlmostEqual(linear, DEFAULTS["max_linear"])
        self.assertEqual(angular, 0.0)

    def test_moderate_error_turns_and_drives_at_once(self):
        linear, angular, _ = policy_command(0.3, 3.0)
        self.assertGreater(linear, 0.0)
        self.assertLess(linear, DEFAULTS["max_linear"])
        self.assertGreater(angular, 0.0)
        linear, angular, _ = policy_command(-0.3, 3.0)
        self.assertGreater(linear, 0.0)
        self.assertLess(angular, 0.0)

    def test_large_error_turns_in_place_without_needing_rear_clearance(self):
        linear, angular, _ = policy_command(1.5, 3.0)
        self.assertEqual(linear, 0.0)
        self.assertAlmostEqual(angular, DEFAULTS["max_angular"])

    def test_obstacle_close_in_front_stops_driving_but_still_turns(self):
        linear, angular, status = policy_command(0.4, 0.2)
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)
        self.assertIn("obstacle", status)

    def test_stops_driving_at_following_distance(self):
        linear, _, _ = policy_command(0.0, DEFAULTS["following_distance"] - 0.01)
        self.assertEqual(linear, 0.0)
        linear, _, _ = policy_command(0.0, DEFAULTS["following_distance"] + 0.5)
        self.assertGreater(linear, 0.0)

    def test_nothing_ahead_on_lidar_still_follows_camera(self):
        linear, _, _ = policy_command(0.0, None)
        self.assertAlmostEqual(linear, DEFAULTS["max_linear"])

    def test_invalid_steering_stops(self):
        for error in (None, NAN, math.inf):
            with self.subTest(error=error):
                self.assertEqual(policy_command(error, 3.0)[:2], (0.0, 0.0))

    def test_zero_stop_distance_disables_obstacle_stop(self):
        linear, _, _ = policy_command(0.0, 0.2, following_distance=0.0, stop_distance=0.0)
        self.assertGreater(linear, 0.0)

    def test_speed_limits_are_parameters(self):
        linear, angular, _ = policy_command(2.0, None, max_linear=0.2, max_angular=1.2,
                                            turn_in_place_angle=3.0)
        self.assertGreater(linear, 0.0)
        self.assertAlmostEqual(angular, 1.2)


class DecideTests(unittest.TestCase):
    def setUp(self):
        self.scan = lds02_scan()
        self.scan.ranges[0] = 3.0

    def decide(self, now=10.0, error=0.0, error_time=9.9, visible=True,
               visible_time=9.9, scan_time=9.9, **overrides):
        return decide(now, error, error_time, visible, visible_time,
                      self.scan, scan_time, settings(**overrides))

    def test_fresh_inputs_follow(self):
        linear, _, _ = self.decide()
        self.assertGreater(linear, 0.0)

    def test_slow_camera_frames_within_timeout_still_follow(self):
        linear, _, _ = self.decide(error_time=9.3, visible_time=9.3)
        self.assertGreater(linear, 0.0)

    def test_stale_or_lost_tracking_stops(self):
        cases = {"stale error": dict(error_time=8.0),
                 "stale visibility": dict(visible_time=8.0),
                 "not visible": dict(visible=False),
                 "no error": dict(error=None)}
        for name, kwargs in cases.items():
            with self.subTest(name):
                self.assertEqual(self.decide(**kwargs)[:2], (0.0, 0.0))

    def test_stale_or_missing_lidar_stops(self):
        self.assertEqual(self.decide(scan_time=8.0)[:2], (0.0, 0.0))
        self.scan = None
        self.assertEqual(self.decide()[:2], (0.0, 0.0))

    def test_steering_bias_is_subtracted(self):
        _, angular, _ = self.decide(error=0.2, steering_bias=0.2)
        self.assertAlmostEqual(angular, 0.0)


if __name__ == "__main__":
    unittest.main()
