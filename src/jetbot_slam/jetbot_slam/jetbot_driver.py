"""ROS 2 Webots plugin using simulator pose as odometry reference.

SIMULATION DIAGNOSTIC ONLY. Requires JetBot.supervisor TRUE and a Z-up world.
Uses actual simulator pose, including collisions/slip, instead of integrating
commanded speed. This privileged pose is NOT available on a physical JetBot.
It does not fix LaserScan orientation, sensor TF, timing or SLAM configuration.
"""
import math

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from tf2_ros import TransformBroadcaster


def wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def relative_planar_pose(position, rotation, origin):
    """Project Webots +X forward / +Z up pose into the initial body frame."""
    x0, y0, yaw0 = origin
    dx, dy = position[0] - x0, position[1] - y0
    c0, s0 = math.cos(yaw0), math.sin(yaw0)
    x = c0 * dx + s0 * dy
    y = -s0 * dx + c0 * dy
    yaw = wrap_angle(math.atan2(rotation[3], rotation[0]) - yaw0)
    return x, y, yaw


class JetBotDriver:
    """Same plugin class and ROS interfaces as the supplied jetbot_driver.py."""
    WHEEL_RADIUS = 0.0299
    WHEEL_SEPARATION = 0.11165
    COMMAND_TIMEOUT = 0.5

    def init(self, webots_node, properties):
        self._robot = webots_node.robot
        self._left_motor = self._robot.getDevice('left_wheel_hinge')
        self._right_motor = self._robot.getDevice('right_wheel_hinge')
        if self._left_motor is None or self._right_motor is None:
            raise RuntimeError('Missing JetBot wheel motors.')
        for motor in (self._left_motor, self._right_motor):
            motor.setPosition(float('inf'))
            motor.setVelocity(0.0)
        if not hasattr(self._robot, 'getSelf'):
            raise RuntimeError('Webots pose test requires a Supervisor API robot wrapper.')
        if hasattr(self._robot, 'getSupervisor') and not self._robot.getSupervisor():
            raise RuntimeError('Set JetBot supervisor TRUE in the source world before launch.')
        self._body = self._robot.getSelf()
        if self._body is None:
            raise RuntimeError('getSelf failed: check JetBot supervisor TRUE.')
        p, r = self._read_world_pose()
        self._origin = (p[0], p[1], math.atan2(r[3], r[0]))
        self._last_pose = (0.0, 0.0, 0.0)
        self._last_time = self._robot.getTime()
        self._target = Twist()
        self._last_command_time = float('-inf')
        self._motor_limit = min(self._left_motor.getMaxVelocity(),
                                self._right_motor.getMaxVelocity())
        if not math.isfinite(self._motor_limit) or self._motor_limit <= 0:
            raise RuntimeError('Invalid wheel speed limit.')

        if not rclpy.ok():
            rclpy.init(args=None)
        self._node = rclpy.create_node('jetbot_driver')
        self._node.set_parameters([
            Parameter('use_sim_time', Parameter.Type.BOOL, True),
        ])
        self._subscription = self._node.create_subscription(
            Twist, '/cmd_vel', self._on_cmd_vel, 1)
        self._odom_publisher = self._node.create_publisher(Odometry, '/odom', 10)
        self._tf_broadcaster = TransformBroadcaster(self._node)
        self._node.get_logger().info(
            'ODOMETRY=WEBOTS_POSE_REFERENCE (simulation only, not wheel odometry).')

    def _read_world_pose(self):
        position = list(self._body.getPosition())
        rotation = list(self._body.getOrientation())
        if len(position) != 3 or len(rotation) != 9 or not all(
                math.isfinite(value) for value in position + rotation):
            raise RuntimeError('Invalid Webots pose; stop and relaunch simulation.')
        return position, rotation

    def _on_cmd_vel(self, message):
        if not all(math.isfinite(v) for v in (message.linear.x, message.angular.z)):
            self._target = Twist()
            return
        self._target = message
        self._last_command_time = self._robot.getTime()

    def _stop(self):
        self._left_motor.setVelocity(0.0)
        self._right_motor.setVelocity(0.0)

    def step(self):
        try:
            self._step()
        except Exception:
            self._stop()
            raise

    def _step(self):
        rclpy.spin_once(self._node, timeout_sec=0)
        now = self._robot.getTime()
        dt = now - self._last_time
        if dt < 0:
            self._target = Twist()
            self._last_command_time = float('-inf')
            raise RuntimeError('Simulation time reset: relaunch driver and SLAM together.')

        position, rotation = self._read_world_pose()
        x, y, yaw = relative_planar_pose(position, rotation, self._origin)
        old_x, old_y, old_yaw = self._last_pose
        vx = vy = wz = 0.0
        if dt > 1e-9:
            world_vx, world_vy = (x - old_x) / dt, (y - old_y) / dt
            vx = math.cos(yaw) * world_vx + math.sin(yaw) * world_vy
            vy = -math.sin(yaw) * world_vx + math.cos(yaw) * world_vy
            wz = wrap_angle(yaw - old_yaw) / dt
        self._last_pose = (x, y, yaw)
        self._last_time = now

        linear, angular = self._target.linear.x, self._target.angular.z
        if now - self._last_command_time > self.COMMAND_TIMEOUT:
            linear = angular = 0.0
        left = (linear - angular * self.WHEEL_SEPARATION / 2) / self.WHEEL_RADIUS
        right = (linear + angular * self.WHEEL_SEPARATION / 2) / self.WHEEL_RADIUS
        scale = max(1.0, max(abs(left), abs(right)) / self._motor_limit)
        self._left_motor.setVelocity(left / scale)
        self._right_motor.setVelocity(right / scale)

        # Webots simulation time: same clock domain as the simulated sensors.
        stamp = Time(sec=int(now), nanosec=int((now - int(now)) * 1_000_000_000))
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        # Small reference uncertainty for this planar simulator-only diagnostic.
        for index, value in ((0, 1e-6), (7, 1e-6), (14, 1e6),
                             (21, 1e6), (28, 1e6), (35, 1e-6)):
            odom.pose.covariance[index] = value
            odom.twist.covariance[index] = value
        self._odom_publisher.publish(odom)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(transform)
