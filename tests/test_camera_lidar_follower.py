"""Behavior tests for the real-robot follower: run after sourcing ROS Humble."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from camera_lidar_follower import (DEFAULTS, decide, front_distance, front_scan,
                                   policy_command, ramp, turn_obstacle)
from sensor_msgs.msg import LaserScan

NAN = float("nan")
INF = float("inf")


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
        self.scan = lds02_scan(fill=INF)  # nothing detected anywhere (genuine clear space)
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


class FrontCoverageTests(unittest.TestCase):
    """Invalid front readings (NaN, 0, self-returns) are unknown, not clear space."""

    def test_classifies_valid_clear_and_invalid_bins(self):
        scan = lds02_scan(fill=INF)
        scan.ranges[0] = 2.0          # valid return
        scan.ranges[1] = 9.0          # beyond range_max: clear
        for index in range(5, 25):    # 20 invalid bins in a row
            scan.ranges[index] = NAN
        nearest, coverage, gap = front_scan(scan)
        self.assertAlmostEqual(nearest, 2.0)
        self.assertAlmostEqual(coverage, 31 / 51)
        self.assertAlmostEqual(gap, 20.0)

    def test_gap_is_contiguous_across_zero(self):
        scan = lds02_scan(fill=INF)
        for index in list(range(355, 360)) + list(range(0, 6)):
            scan.ranges[index] = 0.0
        self.assertAlmostEqual(front_scan(scan)[2], 11.0)

    def test_all_invalid_front_stops_forward_but_still_turns(self):
        scan = lds02_scan(fill=INF)
        for index in list(range(0, 26)) + list(range(335, 360)):
            scan.ranges[index] = NAN
        linear, angular, status = decide(10.0, 0.4, 9.9, True, 9.9, scan, 9.9, settings())
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)
        self.assertIn("coverage", status)

    def test_all_clear_front_follows_at_full_speed(self):
        linear, _, _ = decide(10.0, 0.0, 9.9, True, 9.9, lds02_scan(fill=INF), 9.9, settings())
        self.assertAlmostEqual(linear, DEFAULTS["max_linear"])

    def test_large_gap_with_good_coverage_stops_forward(self):
        scan = lds02_scan(fill=INF)
        for index in range(5, 25):
            scan.ranges[index] = NAN
        linear, _, status = decide(10.0, 0.0, 9.9, True, 9.9, scan, 9.9, settings())
        self.assertEqual(linear, 0.0)
        self.assertIn("gap", status)

    def test_small_gap_still_drives(self):
        scan = lds02_scan(fill=INF)
        for index in range(5, 15):
            scan.ranges[index] = NAN
        linear, _, _ = decide(10.0, 0.0, 9.9, True, 9.9, scan, 9.9, settings())
        self.assertGreater(linear, 0.0)

    def test_coverage_and_gap_checks_can_be_disabled(self):
        scan = lds02_scan()  # NaN everywhere
        linear, _, _ = decide(10.0, 0.0, 9.9, True, 9.9, scan, 9.9,
                              settings(min_front_coverage=0.0, max_front_gap_deg=0.0))
        self.assertAlmostEqual(linear, DEFAULTS["max_linear"])


class TurnClearanceTests(unittest.TestCase):
    """Swept circle around the wheel axle must be clear before turning."""

    def decide_turn(self, scan, error=1.5, **overrides):
        return decide(10.0, error, 9.9, True, 9.9, scan, 9.9, settings(**overrides))

    def test_side_obstacle_inside_swept_circle_blocks_turn(self):
        scan = lds02_scan(fill=INF)
        scan.ranges[90] = 0.25
        linear, angular, status = self.decide_turn(scan)
        self.assertEqual((linear, angular), (0.0, 0.0))
        self.assertIn("turn blocked", status)

    def test_side_obstacle_outside_swept_circle_allows_turn(self):
        scan = lds02_scan(fill=INF)
        scan.ranges[90] = 0.5
        _, angular, _ = self.decide_turn(scan)
        self.assertAlmostEqual(angular, DEFAULTS["max_angular"])

    def test_rear_blind_sector_is_ignored(self):
        scan = lds02_scan(fill=INF)
        scan.ranges[180] = 0.15  # the arm, or anything hidden behind it
        _, angular, _ = self.decide_turn(scan)
        self.assertAlmostEqual(angular, DEFAULTS["max_angular"])

    def test_invalid_bins_are_not_obstacles(self):
        _, angular, _ = self.decide_turn(lds02_scan(fill=INF), error=-1.5)
        self.assertAlmostEqual(angular, -DEFAULTS["max_angular"])
        scan = lds02_scan(fill=INF)
        for index in range(60, 120):
            scan.ranges[index] = NAN
        _, angular, _ = self.decide_turn(scan)
        self.assertAlmostEqual(angular, DEFAULTS["max_angular"])

    def test_distance_is_measured_from_axle_not_lidar(self):
        behind = lds02_scan(fill=INF)
        behind.ranges[180] = 0.33  # 0.394 m from the axle
        self.assertIsNone(turn_obstacle(behind, 0.30, blind_start_deg=0.0, blind_end_deg=0.0))
        ahead = lds02_scan(fill=INF)
        ahead.ranges[0] = 0.33  # 0.266 m from the axle
        self.assertAlmostEqual(turn_obstacle(ahead, 0.30, blind_start_deg=0.0, blind_end_deg=0.0),
                               0.266, places=3)

    def test_turn_clearance_zero_disables_check(self):
        scan = lds02_scan(fill=INF)
        scan.ranges[90] = 0.25
        _, angular, _ = self.decide_turn(scan, turn_clearance=0.0)
        self.assertAlmostEqual(angular, DEFAULTS["max_angular"])

    def test_blocked_turn_keeps_forward_rules(self):
        scan = lds02_scan(fill=INF)
        scan.ranges[0] = 3.0
        scan.ranges[90] = 0.25
        linear, angular, _ = self.decide_turn(scan, error=0.3)
        self.assertEqual(angular, 0.0)
        self.assertGreater(linear, 0.0)


class OwnerDistanceTests(unittest.TestCase):
    """Camera owner distance drives the approach; LiDAR only protects against collisions."""

    def scan_with(self, overrides):
        scan = lds02_scan(fill=INF)
        for index, value in overrides.items():
            scan.ranges[index] = value
        return scan

    def run_decide(self, scan, distance=None, distance_time=9.9, error=0.0, **overrides):
        return decide(10.0, error, 9.9, True, 9.9, scan, 9.9, settings(**overrides),
                      owner_distance=distance, owner_distance_time=distance_time)

    def test_object_ahead_does_not_end_the_approach(self):
        linear, _, status = self.run_decide(self.scan_with({0: 0.6}), distance=2.0)
        self.assertAlmostEqual(linear, DEFAULTS["max_linear"])
        self.assertIn("camera", status)

    def test_camera_distance_stops_at_following_distance(self):
        linear, _, status = self.run_decide(self.scan_with({}), distance=0.7)
        self.assertEqual(linear, 0.0)
        self.assertIn("following distance", status)

    def test_lidar_obstacle_stop_still_applies(self):
        linear, _, status = self.run_decide(self.scan_with({0: 0.3}), distance=2.0)
        self.assertEqual(linear, 0.0)
        self.assertIn("obstacle", status)

    def test_coverage_failure_still_stops_forward(self):
        scan = self.scan_with({i: NAN for i in list(range(0, 26)) + list(range(335, 360))})
        linear, _, status = self.run_decide(scan, distance=2.0)
        self.assertEqual(linear, 0.0)
        self.assertIn("coverage", status)

    def test_stale_camera_distance_falls_back_to_lidar(self):
        linear, _, status = self.run_decide(self.scan_with({0: 0.6}), distance=2.0,
                                            distance_time=8.0)
        self.assertEqual(linear, 0.0)  # LiDAR 0.6 m < 0.8 m following distance
        linear, _, status = self.run_decide(self.scan_with({0: 3.0}), distance=None)
        self.assertGreater(linear, 0.0)
        self.assertIn("LiDAR", status)

    def test_fallback_can_be_disabled(self):
        linear, angular, status = self.run_decide(self.scan_with({0: 3.0}), distance=None,
                                                  error=0.3, lidar_distance_fallback=0.0)
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)
        self.assertIn("no owner distance", status)

    def test_invalid_camera_distance_is_ignored(self):
        for value in (NAN, INF, -1.0):
            with self.subTest(value=value):
                linear, _, status = self.run_decide(self.scan_with({0: 3.0}), distance=value)
                self.assertIn("LiDAR", status)


class RampTests(unittest.TestCase):
    def test_increase_is_limited_per_tick(self):
        self.assertAlmostEqual(ramp(0.0, 0.10, 0.25, 0.05), 0.0125)
        self.assertAlmostEqual(ramp(0.05, 0.10, 0.25, 0.05), 0.0625)
        self.assertAlmostEqual(ramp(0.095, 0.10, 0.25, 0.05), 0.10)

    def test_decrease_and_stop_are_immediate(self):
        self.assertEqual(ramp(0.10, 0.02, 0.25, 0.05), 0.02)
        self.assertEqual(ramp(0.10, 0.0, 0.25, 0.05), 0.0)
        self.assertEqual(ramp(-0.6, 0.0, 1.5, 0.05), 0.0)

    def test_sign_change_drops_to_zero_then_ramps(self):
        self.assertAlmostEqual(ramp(0.6, -0.6, 1.5, 0.05), -0.075)

    def test_negative_direction_is_symmetric(self):
        self.assertAlmostEqual(ramp(0.0, -0.6, 1.5, 0.05), -0.075)
        self.assertAlmostEqual(ramp(-0.3, -0.6, 1.5, 0.05), -0.375)

    def test_zero_accel_disables_ramp(self):
        self.assertEqual(ramp(0.0, 0.10, 0.0, 0.05), 0.10)

    def test_invalid_dt_does_not_jump(self):
        self.assertEqual(ramp(0.0, 0.10, 0.25, -1.0), 0.0)
        self.assertEqual(ramp(0.0, 0.10, 0.25, math.nan), 0.0)


if __name__ == "__main__":
    unittest.main()
