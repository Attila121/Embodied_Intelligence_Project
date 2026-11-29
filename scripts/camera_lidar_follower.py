#!/usr/bin/env python3
"""Follow the cap wearer: camera steering for direction, front LiDAR for distance.

Default output is /following/safe_cmd_vel (dry run). For hardware run this node
ON THE ROBOT and remap that output to /cmd_vel, so loss of laptop/network stops
locally. Standalone: does not need following_guard.py (the simulation guard).

Only two safety stops remain, both adjustable as ROS parameters:
- stale or lost tracking/LiDAR (vision_timeout, scan_timeout) stops the robot;
- an obstacle closer than stop_distance in the front sector stops forward
  driving (turning in place is still allowed). stop_distance:=0.0 disables it.
The LiDAR is only read in the front sector, so the arm's rear blind spot and
empty (NaN) bins no longer block motion. No path planning around obstacles.
"""

import math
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
}


def clamp(value, limit):
    return max(-limit, min(limit, value))


def front_distance(scan, half_angle_deg=25.0, ignore_closer_than=0.10):
    """Nearest valid return within +-half_angle_deg of straight ahead, or None.

    NaN/inf bins, zero readings and anything outside the front sector are skipped,
    so blind sectors elsewhere (the arm behind the robot) do not matter.
    """
    limit = math.radians(half_angle_deg)
    range_max = scan.range_max if math.isfinite(scan.range_max) and scan.range_max > 0 else math.inf
    nearest = None
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not ignore_closer_than < distance <= range_max:
            continue
        angle = scan.angle_min + index * scan.angle_increment
        if abs(math.atan2(math.sin(angle), math.cos(angle))) <= limit:
            nearest = distance if nearest is None else min(nearest, distance)
    return nearest


def policy_command(error, front, following_distance=DEFAULTS['following_distance'],
                   stop_distance=DEFAULTS['stop_distance'],
                   max_linear=DEFAULTS['max_linear'], max_angular=DEFAULTS['max_angular'],
                   linear_gain=DEFAULTS['linear_gain'], turn_gain=DEFAULTS['turn_gain'],
                   turn_in_place_angle=DEFAULTS['turn_in_place_angle']):
    """Turn and drive at the same time; slow down forward motion as the error grows."""
    if error is None or not math.isfinite(error):
        return 0.0, 0.0, 'no valid camera steering'
    angular = clamp(turn_gain * error, max_angular)
    alignment = max(0.0, 1.0 - abs(error) / turn_in_place_angle)
    if front is None:
        return max_linear * alignment, angular, 'following (nothing ahead on LiDAR)'
    if stop_distance > 0.0 and front <= stop_distance:
        return 0.0, angular, f'obstacle ahead at {front:.2f} m: turning only'
    if front <= following_distance:
        return 0.0, angular, 'at following distance'
    linear = min(max_linear, linear_gain * (front - following_distance)) * alignment
    return linear, angular, 'following'


def decide(now, error, error_time, visible, visible_time, scan, scan_time, settings):
    """Whole decision for one control tick; stops on stale tracking or LiDAR."""
    vision_timeout = settings['vision_timeout']
    if not (visible and error is not None and error_time is not None
            and visible_time is not None
            and 0.0 <= now - error_time < vision_timeout
            and 0.0 <= now - visible_time < vision_timeout):
        return 0.0, 0.0, 'owner/robot tracking missing or stale'
    if scan is None or scan_time is None or not 0.0 <= now - scan_time < settings['scan_timeout']:
        return 0.0, 0.0, 'waiting for fresh LiDAR'
    bias = settings['steering_bias']
    error = math.atan2(math.sin(error - bias), math.cos(error - bias))
    front = front_distance(scan, settings['front_half_angle_deg'], settings['ignore_closer_than'])
    return policy_command(
        error, front,
        following_distance=settings['following_distance'],
        stop_distance=settings['stop_distance'],
        max_linear=settings['max_linear'], max_angular=settings['max_angular'],
        linear_gain=settings['linear_gain'], turn_gain=settings['turn_gain'],
        turn_in_place_angle=settings['turn_in_place_angle'])


class CameraLidarFollower(Node):
    def __init__(self):
        super().__init__('camera_lidar_follower')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.error = self.error_time = self.visible_time = None
        self.scan = self.scan_time = None
        self.visible = False
        self.publisher = self.create_publisher(Twist, '/following/safe_cmd_vel', 1)
        self.error_sub = self.create_subscription(Float64, '/owner/steering_error', self.on_error, 1)
        self.visible_sub = self.create_subscription(Bool, '/owner/visible', self.on_visible, 1)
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
            f'{settings["stop_distance"] or "off"}')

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

    def on_visible(self, message):
        self.visible, self.visible_time = bool(message.data), time.monotonic()
        if not self.visible:
            self.error = None

    def update(self):
        linear, angular, status = decide(
            time.monotonic(), self.error, self.error_time, self.visible,
            self.visible_time, self.scan, self.scan_time, self.settings())
        output = Twist()
        output.linear.x, output.angular.z = linear, angular
        self.publisher.publish(output)
        if status != self.status:
            self.get_logger().info(status)
            self.status = status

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
