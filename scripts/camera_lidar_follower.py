#!/usr/bin/env python3
"""Follow the cap wearer: camera for direction and owner distance, LiDAR for collisions.

Owner distance comes from /owner/distance (metres, published by the camera preview
once the floor rectangle is measured). It is measured from the robot's sticker
midpoint to the owner's feet. Without a fresh camera distance the nearest front
LiDAR return is used instead (lidar_distance_fallback:=0.0 turns this off, then
the robot only turns). The LiDAR never ends the approach while a camera distance
exists; it only provides the collision stops below.

Default output is /following/safe_cmd_vel (dry run). For hardware run this node
ON THE ROBOT and remap that output to /cmd_vel, so loss of laptop/network stops
locally. Standalone: does not need following_guard.py (the simulation guard).

Safety stops, all adjustable as ROS parameters:
- stale or lost tracking/LiDAR (vision_timeout, scan_timeout) stops the robot;
- an obstacle closer than stop_distance in the front sector stops forward
  driving (turning in place is still allowed). stop_distance:=0.0 disables it;
- too few usable front readings stop forward driving: NaN, zero, -inf and
  self-returns are unknown, while +inf / beyond range_max is genuine clear
  space. min_front_coverage:=0.0 and max_front_gap_deg:=0.0 disable it;
- turning needs a clear swept circle of turn_clearance around the wheel axle
  (LiDAR offset sensor_offset_x). The arm's rear blind sector
  (blind_sector_start_deg..blind_sector_end_deg) is ignored, so obstacles
  hidden there are NOT checked. turn_clearance:=0.0 disables it.
Speed-ups are limited by max_linear_accel / max_angular_accel (0 = off); every
slow-down and stop is applied immediately. No path planning around obstacles.
"""

import math
import re
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64

DEFAULTS = {
    'vision_timeout': 1.0,         # s; camera preview runs at about 5 fps
    'scan_timeout': 1.0,           # s; LDS-02 runs at about 7 Hz
    'following_distance': 0.8,     # m; stop approaching at this front range
    'stop_distance': 0.35,         # m; obstacle stop for forward driving, 0 = off
    'max_linear': 0.10,            # m/s (Waffle Pi hardware maximum 0.26)
    'max_angular': 0.6,            # rad/s (Waffle Pi hardware maximum 1.82)
    'linear_gain': 0.5,            # 1/s, forward speed per metre beyond following_distance
    'turn_gain': 1.0,              # rad/s per rad of steering error
    'turn_in_place_angle': 0.8,    # rad; at or above this error the robot only turns
    'front_half_angle_deg': 25.0,  # LiDAR sector used for distance and obstacle stop
    'ignore_closer_than': 0.10,    # m; drop zero readings and returns from the robot itself
    'steering_bias': 0.0,          # rad; subtracted from the camera steering error
    'min_front_coverage': 0.5,     # share of usable front bins needed to drive, 0 = off
    'max_front_gap_deg': 15.0,     # deg; longest run of unknown front bins allowed, 0 = off
    'turn_clearance': 0.30,        # m; swept radius around the axle that must be clear, 0 = off
    'sensor_offset_x': -0.064,     # m; LiDAR position ahead of the axle (Waffle Pi)
    'blind_sector_start_deg': 150.0,  # rear sector hidden by the arm, ignored for turning
    'blind_sector_end_deg': 230.0,
    'lidar_distance_fallback': 1.0,  # 1 = use front LiDAR as owner distance without camera, 0 = off
    'max_linear_accel': 0.25,      # m/s^2 for speeding up, 0 = off; slowing down is immediate
    'max_angular_accel': 1.5,      # rad/s^2 for speeding up, 0 = off
}
MAX_RAMP_DT = 0.2  # s; a stalled timer must not allow a large jump


def clamp(value, limit):
    return max(-limit, min(limit, value))


def ramp(previous, target, max_accel, dt):
    """Limit speeding up to max_accel*dt per tick; slowing down and stopping are immediate.

    A sign change drops to zero at once and then speeds up in the new direction.
    """
    if max_accel <= 0.0:
        return target
    if target == 0.0 or (previous * target > 0.0 and abs(target) <= abs(previous)):
        return target
    start = previous if previous * target > 0.0 else 0.0
    if not math.isfinite(dt) or dt <= 0.0:
        return start
    step = max_accel * min(dt, MAX_RAMP_DT)
    return math.copysign(min(abs(target), abs(start) + step), target)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def classify(distance, range_max, closest):
    """'valid' return, 'clear' (nothing detected, REP 117 +inf) or 'invalid' (unknown)."""
    if distance == math.inf or (math.isfinite(distance) and distance > range_max):
        return 'clear'
    if math.isfinite(distance) and distance > closest:
        return 'valid'
    return 'invalid'  # NaN, -inf, zero, below range_min or a self-return


def scan_limits(scan, ignore_closer_than):
    range_max = scan.range_max if math.isfinite(scan.range_max) and scan.range_max > 0 else math.inf
    range_min = scan.range_min if math.isfinite(scan.range_min) else 0.0
    return range_max, max(ignore_closer_than, range_min)


def front_scan(scan, half_angle_deg=25.0, ignore_closer_than=0.10):
    """Front sector: (nearest valid return or None, usable share, longest unknown gap in deg).

    Usable bins are valid returns and genuine clear space. Anything outside the
    front sector is skipped, so blind sectors elsewhere do not matter here.
    """
    limit = math.radians(half_angle_deg)
    range_max, closest = scan_limits(scan, ignore_closer_than)
    nearest, bins = None, []
    for index, distance in enumerate(scan.ranges):
        angle = wrap(scan.angle_min + index * scan.angle_increment)
        if abs(angle) > limit:
            continue
        kind = classify(distance, range_max, closest)
        bins.append((angle, kind))
        if kind == 'valid':
            nearest = distance if nearest is None else min(nearest, distance)
    if not bins:
        return None, 0.0, math.degrees(2 * limit)
    bins.sort()
    usable = sum(kind != 'invalid' for _, kind in bins)
    run = longest = 0
    for _, kind in bins:
        run = run + 1 if kind == 'invalid' else 0
        longest = max(longest, run)
    return nearest, usable / len(bins), longest * math.degrees(abs(scan.angle_increment))


def front_distance(scan, half_angle_deg=25.0, ignore_closer_than=0.10):
    """Nearest valid return within +-half_angle_deg of straight ahead, or None."""
    return front_scan(scan, half_angle_deg, ignore_closer_than)[0]


def in_sector(angle_deg, start_deg, end_deg):
    """True if angle lies in start..end (degrees, counter-clockwise, may wrap); empty if equal."""
    if start_deg % 360.0 == end_deg % 360.0:
        return False
    return (angle_deg - start_deg) % 360.0 <= (end_deg - start_deg) % 360.0


def turn_obstacle(scan, clearance, sensor_offset_x=DEFAULTS['sensor_offset_x'],
                  ignore_closer_than=DEFAULTS['ignore_closer_than'],
                  blind_start_deg=DEFAULTS['blind_sector_start_deg'],
                  blind_end_deg=DEFAULTS['blind_sector_end_deg']):
    """Distance from the wheel axle of the nearest valid return inside the swept circle, or None.

    Returns are moved from the LiDAR to the rotation centre (sensor_offset_x).
    Unknown bins are not obstacles; the rear blind sector is skipped entirely.
    """
    range_max, closest = scan_limits(scan, ignore_closer_than)
    nearest = None
    for index, distance in enumerate(scan.ranges):
        if classify(distance, range_max, closest) != 'valid':
            continue
        angle = scan.angle_min + index * scan.angle_increment
        if in_sector(math.degrees(angle) % 360.0, blind_start_deg, blind_end_deg):
            continue
        reach = math.hypot(distance * math.cos(angle) + sensor_offset_x,
                           distance * math.sin(angle))
        if reach < clearance:
            nearest = reach if nearest is None else min(nearest, reach)
    return nearest


def policy_command(error, front, following_distance=DEFAULTS['following_distance'],
                   stop_distance=DEFAULTS['stop_distance'],
                   max_linear=DEFAULTS['max_linear'], max_angular=DEFAULTS['max_angular'],
                   linear_gain=DEFAULTS['linear_gain'], turn_gain=DEFAULTS['turn_gain'],
                   turn_in_place_angle=DEFAULTS['turn_in_place_angle'],
                   front_problem=None, turn_problem=None, owner_distance=None,
                   lidar_distance_fallback=True):
    """Turn and drive at the same time; slow down forward motion as the error grows.

    front_problem (unusable front LiDAR) stops forward driving; turn_problem
    (obstacle in the swept circle) stops turning. Each is a status text or None.
    owner_distance (camera, metres) sets the approach; `front` is then only used
    for the obstacle stop. Without it, `front` is the distance if the fallback is on.
    """
    if error is None or not math.isfinite(error):
        return 0.0, 0.0, 'no valid camera steering'
    angular = clamp(turn_gain * error, max_angular)
    note = ''
    if turn_problem and angular != 0.0:
        angular, note = 0.0, f'; {turn_problem}'
    alignment = max(0.0, 1.0 - abs(error) / turn_in_place_angle)
    if front_problem:
        return 0.0, angular, f'{front_problem}: turning only{note}'
    if stop_distance > 0.0 and front is not None and front <= stop_distance:
        return 0.0, angular, f'obstacle ahead at {front:.2f} m: turning only{note}'
    if owner_distance is not None:
        distance, source = owner_distance, 'camera'
    elif not lidar_distance_fallback:
        return 0.0, angular, f'no owner distance: turning only{note}'
    elif front is None:
        return max_linear * alignment, angular, f'following (nothing ahead on LiDAR){note}'
    else:
        distance, source = front, 'LiDAR'
    if distance <= following_distance:
        return 0.0, angular, f'at following distance ({source} {distance:.2f} m){note}'
    linear = min(max_linear, linear_gain * (distance - following_distance)) * alignment
    return linear, angular, f'following ({source} {distance:.2f} m){note}'


def decide(now, error, error_time, visible, visible_time, scan, scan_time, settings,
           owner_distance=None, owner_distance_time=None):
    """Whole decision for one control tick; stops on stale tracking or LiDAR."""
    vision_timeout = settings['vision_timeout']
    if not (visible and error is not None and error_time is not None
            and visible_time is not None
            and 0.0 <= now - error_time < vision_timeout
            and 0.0 <= now - visible_time < vision_timeout):
        return 0.0, 0.0, 'owner/robot tracking missing or stale'
    if scan is None or scan_time is None or not 0.0 <= now - scan_time < settings['scan_timeout']:
        return 0.0, 0.0, 'waiting for fresh LiDAR'
    if not (owner_distance is not None and math.isfinite(owner_distance)
            and owner_distance >= 0.0 and owner_distance_time is not None
            and 0.0 <= now - owner_distance_time < vision_timeout):
        owner_distance = None
    bias = settings['steering_bias']
    error = math.atan2(math.sin(error - bias), math.cos(error - bias))
    front, coverage, gap = front_scan(
        scan, settings['front_half_angle_deg'], settings['ignore_closer_than'])
    front_problem = turn_problem = None
    if settings['min_front_coverage'] > 0.0 and coverage < settings['min_front_coverage']:
        front_problem = f'insufficient front LiDAR coverage ({coverage:.0%})'
    elif settings['max_front_gap_deg'] > 0.0 and gap > settings['max_front_gap_deg']:
        front_problem = f'front LiDAR gap of {gap:.0f} deg'
    if settings['turn_clearance'] > 0.0:
        obstacle = turn_obstacle(
            scan, settings['turn_clearance'], settings['sensor_offset_x'],
            settings['ignore_closer_than'], settings['blind_sector_start_deg'],
            settings['blind_sector_end_deg'])
        if obstacle is not None:
            turn_problem = f'turn blocked: obstacle {obstacle:.2f} m from axle'
    return policy_command(
        error, front,
        following_distance=settings['following_distance'],
        stop_distance=settings['stop_distance'],
        max_linear=settings['max_linear'], max_angular=settings['max_angular'],
        linear_gain=settings['linear_gain'], turn_gain=settings['turn_gain'],
        turn_in_place_angle=settings['turn_in_place_angle'],
        front_problem=front_problem, turn_problem=turn_problem,
        owner_distance=owner_distance,
        lidar_distance_fallback=settings['lidar_distance_fallback'] > 0.0)


class CameraLidarFollower(Node):
    def __init__(self):
        super().__init__('camera_lidar_follower')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.error = self.error_time = self.visible_time = None
        self.distance = self.distance_time = None
        self.command = (0.0, 0.0)
        self.command_time = None
        self.scan = self.scan_time = None
        self.visible = False
        self.publisher = self.create_publisher(Twist, '/following/safe_cmd_vel', 1)
        self.error_sub = self.create_subscription(Float64, '/owner/steering_error', self.on_error, 1)
        self.visible_sub = self.create_subscription(Bool, '/owner/visible', self.on_visible, 1)
        self.distance_sub = self.create_subscription(
            Float64, '/owner/distance', self.on_distance, 1)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.on_scan,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.status = None
        self.timer = self.create_timer(0.05, self.update,
                                       clock=Clock(clock_type=ClockType.STEADY_TIME))
        settings = self.settings()
        self.get_logger().info(
            f'Output: {self.publisher.topic_name}; caps {settings["max_linear"]} m/s, '
            f'{settings["max_angular"]} rad/s; following distance '
            f'{settings["following_distance"]} m; obstacle stop '
            f'{settings["stop_distance"] or "off"} m; front coverage '
            f'{settings["min_front_coverage"] or "off"}, gap '
            f'{settings["max_front_gap_deg"] or "off"} deg; turn clearance '
            f'{settings["turn_clearance"] or "off"} m (rear '
            f'{settings["blind_sector_start_deg"]:.0f}-{settings["blind_sector_end_deg"]:.0f} deg '
            f'ignored); owner distance from /owner/distance, LiDAR fallback '
            f'{"on" if settings["lidar_distance_fallback"] > 0 else "off"}; accel limits '
            f'{settings["max_linear_accel"] or "off"} m/s^2, '
            f'{settings["max_angular_accel"] or "off"} rad/s^2')

    def settings(self):
        """Read parameters every tick so `ros2 param set` takes effect immediately."""
        values = {}
        for name, default in DEFAULTS.items():
            value = float(self.get_parameter(name).value)
            values[name] = value if math.isfinite(value) else default
        for name in ('max_linear', 'max_angular', 'vision_timeout', 'scan_timeout',
                     'turn_in_place_angle'):
            if values[name] <= 0.0:
                values[name] = DEFAULTS[name]
        return values

    def on_scan(self, message):
        self.scan, self.scan_time = message, time.monotonic()

    def on_error(self, message):
        self.error = float(message.data) if math.isfinite(message.data) else None
        self.error_time = time.monotonic()

    def on_distance(self, message):
        self.distance = float(message.data) if math.isfinite(message.data) else None
        self.distance_time = time.monotonic()

    def on_visible(self, message):
        self.visible, self.visible_time = bool(message.data), time.monotonic()
        if not self.visible:
            self.error = self.distance = None

    def update(self):
        now = time.monotonic()
        settings = self.settings()
        linear, angular, status = decide(
            now, self.error, self.error_time, self.visible,
            self.visible_time, self.scan, self.scan_time, settings,
            owner_distance=self.distance, owner_distance_time=self.distance_time)
        dt = 0.0 if self.command_time is None else now - self.command_time
        linear = ramp(self.command[0], linear, settings['max_linear_accel'], dt)
        angular = ramp(self.command[1], angular, settings['max_angular_accel'], dt)
        self.command, self.command_time = (linear, angular), now
        output = Twist()
        output.linear.x, output.angular.z = linear, angular
        self.publisher.publish(output)
        kind = re.sub(r'\d+(\.\d+)?', '#', status)  # log state changes, not every new distance
        if kind != self.status:
            self.get_logger().info(status)
            self.status = kind

    def stop(self):
        for _ in range(3):
            if rclpy.ok():
                self.publisher.publish(Twist())
                time.sleep(0.05)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = None
    try:
        node = CameraLidarFollower()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if node is not None:
            node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
