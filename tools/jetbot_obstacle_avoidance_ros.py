#!/usr/bin/env python3
"""ROS 2 Humble reactive avoidance for the supplied Webots JetBot.

Input: /scan (LaserScan, frame scan). Output: /cmd_vel (Twist, m/s and rad/s).
Requires scan +X aligned with base_link +X, as in the supplied static TF.
Does not load a map, navigate to a goal, identify objects or guarantee coverage.
Finite returns only: unobserved sectors are not assumed to be clear.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data


def scan_sectors(scan, yaw_offset_deg=0.0):
    """Use LaserScan's own angle metadata, not Webots range-image indexing."""
    metadata = (scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
    if (not scan.ranges or not all(math.isfinite(v) for v in metadata)
            or scan.angle_increment == 0 or scan.range_min < 0
            or scan.range_max <= scan.range_min):
        raise ValueError('Invalid LaserScan metadata')
    groups = {name: [] for name in ('front', 'left', 'right', 'nearest')}
    offset = math.radians(yaw_offset_deg)
    for i, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        angle = scan.angle_min + i * scan.angle_increment + offset
        angle = math.degrees(math.atan2(math.sin(angle), math.cos(angle)))
        groups['nearest'].append(distance)
        if abs(angle) <= 40:
            groups['front'].append(distance)
        elif 40 < angle <= 110:
            groups['left'].append(distance)
        elif -110 <= angle < -40:
            groups['right'].append(distance)
    return {key: min(values) if values else None for key, values in groups.items()}


class ReactiveAvoidance:
    def __init__(self, speed=0.04, turn_speed=0.30, avoid=0.50,
                 clear=0.65, clearance=0.18, turn_timeout=12.0):
        if not (speed > 0 and turn_speed > 0 and 0 < clearance < avoid < clear
                and turn_timeout > 0):
            raise ValueError('Require speeds > 0 and 0 < clearance < avoid < clear')
        self.speed, self.turn_speed = speed, turn_speed
        self.avoid, self.clear = avoid, clear
        self.clearance, self.turn_timeout = clearance, turn_timeout
        self.state = 'FORWARD'
        self.turn_started = 0.0
        self.direction = 1.0

    def decide(self, distances, sim_time):
        if self.state == 'BLOCKED':
            return 0.0, 0.0, 'BLOCKED_RESTART_REQUIRED'
        front = distances['front']
        nearest = distances['nearest']
        if front is None or nearest is None:
            return 0.0, 0.0, 'STOP_NO_VALID_FRONT'
        if nearest < self.clearance:
            return 0.0, 0.0, 'STOP_TOO_CLOSE'
        if self.state == 'FORWARD' and front < self.avoid:
            left, right = distances['left'], distances['right']
            left_score = left if left is not None else 0.0
            right_score = right if right is not None else 0.0
            if max(left_score, right_score) < self.clearance:
                return 0.0, 0.0, 'STOP_NO_TURN_SPACE'
            self.direction = 1.0 if left_score >= right_score else -1.0
            self.turn_started = sim_time
            self.state = 'TURN'
        if self.state == 'TURN':
            elapsed = sim_time - self.turn_started
            if elapsed > self.turn_timeout:
                self.state = 'BLOCKED'
                return 0.0, 0.0, 'BLOCKED_RESTART_REQUIRED'
            if elapsed >= 0.5 and front > self.clear:
                self.state = 'FORWARD'
                return 0.0, 0.0, 'TURN_COMPLETE'
            return 0.0, self.direction * self.turn_speed, 'TURN_LEFT' if self.direction > 0 else 'TURN_RIGHT'
        return self.speed, 0.0, 'FORWARD'


class AvoidanceNode(Node):
    def __init__(self):
        super().__init__('jetbot_obstacle_avoidance')
        defaults = {
            'enabled': True, 'speed': 0.04, 'turn_speed': 0.30,
            'avoid_distance': 0.50, 'clear_distance': 0.65,
            'body_clearance': 0.18, 'max_turn_time': 12.0,
            'scan_timeout_wall': 1.0, 'scan_max_age_sim': 0.7,
            'scan_yaw_offset_deg': 0.0, 'expected_scan_frame': 'scan',
        }
        params = {key: self.declare_parameter(key, value).value for key, value in defaults.items()}
        if params['scan_timeout_wall'] <= 0 or params['scan_max_age_sim'] <= 0:
            raise ValueError('Scan timeouts must be positive')
        self.config = params
        self.logic = ReactiveAvoidance(params['speed'], params['turn_speed'],
            params['avoid_distance'], params['clear_distance'],
            params['body_clearance'], params['max_turn_time'])
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscription = self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.distances = None
        self.received_wall = None
        self.stamp_sim = None
        self.scan_error = 'WAIT_SCAN'
        self.last_sim = None
        self.last_log = -float('inf')
        self.last_status = None
        self.reset_detected = False
        # Publish at 10 Hz even during a sensor pause so stale scans command STOP.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.1, self.control, clock=self.wall_clock)
        self.get_logger().info(
            'READY: /scan -> /cmd_vel. Stop teleop/Nav2 first. Ctrl+C to stop. '
            'Reactive avoidance only; no map goal navigation.')

    def on_scan(self, message):
        self.received_wall = time.monotonic()
        self.stamp_sim = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        expected = self.config['expected_scan_frame'].lstrip('/')
        if message.header.frame_id.lstrip('/') != expected:
            self.distances = None
            self.scan_error = 'STOP_SCAN_FRAME_MISMATCH'
            return
        try:
            self.distances = scan_sectors(message, self.config['scan_yaw_offset_deg'])
            self.scan_error = ''
        except ValueError:
            self.distances = None
            self.scan_error = 'STOP_INVALID_SCAN'

    def control(self):
        wall = time.monotonic()
        sim = self.get_clock().now().nanoseconds * 1e-9
        if self.last_sim is not None and sim < self.last_sim - 1e-6:
            self.reset_detected = True
        self.last_sim = sim
        linear = angular = 0.0
        if not self.config['enabled']:
            status = 'DISABLED'
        elif self.reset_detected:
            status = 'STOP_TIME_RESET_RESTART_NODE'
        elif self.received_wall is None:
            status = 'WAIT_SCAN'
        elif wall - self.received_wall > self.config['scan_timeout_wall']:
            status = 'STOP_SCAN_TIMEOUT'
        elif self.distances is None:
            status = self.scan_error
        elif sim - self.stamp_sim > self.config['scan_max_age_sim'] or self.stamp_sim - sim > 0.2:
            status = 'STOP_SCAN_TIME_MISMATCH'
        else:
            linear, angular, status = self.logic.decide(self.distances, sim)
        command = Twist()
        command.linear.x, command.angular.z = linear, angular
        self.publisher.publish(command)
        if status != self.last_status or wall - self.last_log >= 1.0:
            values = self.distances or {}
            def fmt(key):
                value = values.get(key)
                return '--' if value is None else f'{value:.2f}'
            self.get_logger().info(
                f'{status} | front={fmt("front")} left={fmt("left")} '
                f'right={fmt("right")} nearest={fmt("nearest")} '
                f'| v={linear:.2f}m/s w={angular:.2f}rad/s')
            self.last_status, self.last_log = status, wall

    def stop(self):
        if rclpy.ok():
            self.publisher.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AvoidanceNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
