from __future__ import print_function
import math
import sys
import time

import rospy
import tf
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan

DURATION = 0.4
COMMAND_LINEAR = 0.08
START_CLEARANCE = 0.450
STOP_CLEARANCE = 0.350
SCAN_MAX_AGE = 0.5
POSE_MAX_AGE = 0.8

class Guard(object):
    def __init__(self):
        self.scan_state = None
        self.pose_state = None

        listener = tf.TransformListener()
        listener.waitForTransform(
            "base_link", "laser", rospy.Time(0), rospy.Duration(8.0)
        )
        translation, rotation = listener.lookupTransform(
            "base_link", "laser", rospy.Time(0)
        )

        self.tx = translation[0]
        self.ty = translation[1]
        self.yaw = tf.transformations.euler_from_quaternion(rotation)[2]

        print("LASER_YAW_DEG: {:.2f}".format(math.degrees(self.yaw)))

        if abs(abs(self.yaw) - math.pi) > math.radians(10):
            raise RuntimeError("UNEXPECTED_LIDAR_YAW")

        if rospy.get_param("/hector_slam/base_frame", "") != "base_link":
            raise RuntimeError("HECTOR_BASE_FRAME_MISMATCH")

        self.publisher = rospy.Publisher(
            "/cmd_vel", Twist, queue_size=1, latch=False
        )

        rospy.Subscriber(
            "/scan", LaserScan, self.on_scan, queue_size=1
        )

        rospy.Subscriber(
            "/slam_out_pose", PoseStamped, self.on_pose, queue_size=1
        )

    def on_scan(self, msg):
        if msg.header.frame_id != "laser":
            self.scan_state = None
            return

        distances = []
        bins = [0] * 6

        for i, distance in enumerate(msg.ranges):
            if math.isnan(distance) or math.isinf(distance):
                continue

            if not msg.range_min <= distance <= msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment + self.yaw
            angle = math.atan2(math.sin(angle), math.cos(angle))

            if abs(angle) > math.radians(30):
                continue

            x = self.tx + distance * math.cos(angle)
            y = self.ty + distance * math.sin(angle)

            degrees = math.degrees(angle)
            index = max(0, min(5, int((degrees + 30.0) / 10.0)))
            bins[index] += 1
            if x > 0:
                distances.append(x)

        nearest = min(distances) if distances and min(bins) >= 2 else None

        self.scan_state = (
            time.time(),
            msg.header.stamp.to_sec(),
            len(distances),
            nearest
        )

    def on_pose(self, msg):
        self.pose_state = (
            time.time(),
            msg.header.stamp.to_sec(),
            msg
        )

    def check(self, threshold):
        now = time.time()

        if self.scan_state is None:
            raise RuntimeError("NO_VALID_SCAN")

        if self.pose_state is None:
            raise RuntimeError("NO_HECTOR_POSE")

        scan_wall, scan_stamp, count, nearest = self.scan_state
        pose_wall, pose_stamp, pose = self.pose_state

        if now - scan_wall > SCAN_MAX_AGE:
            raise RuntimeError("SCAN_RECEPTION_STALE")

        if abs(now - scan_stamp) > 1.0:
            raise RuntimeError("SCAN_TIMESTAMP_STALE")

        if now - pose_wall > POSE_MAX_AGE:
            raise RuntimeError("HECTOR_POSE_STALE")

        if abs(now - pose_stamp) > 1.5:
            raise RuntimeError("HECTOR_TIMESTAMP_STALE")

        if count < 10 or nearest is None:
            raise RuntimeError("FRONT_SCAN_INSUFFICIENT")

        if nearest <= threshold:
            raise RuntimeError(
                "FRONT_BLOCKED_{:.3f}m".format(nearest)
            )

        return nearest, pose.pose

    def stop(self):
        command = Twist()

        for i in range(8):
            try:
                self.publisher.publish(command)
                rospy.sleep(0.05)
            except Exception:
                break

def pose_values(pose):
    q = pose.orientation
    yaw = math.atan2(
        2 * (q.w * q.z + q.x * q.y),
        1 - 2 * (q.y * q.y + q.z * q.z)
    )
    return pose.position.x, pose.position.y, math.degrees(yaw)

def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ("--check", "--run"):
        print("USAGE: python floor_motion_test.py --check|--run")
        return 2

    mode = sys.argv[1]
    rospy.init_node("cs532_floor_motion_test", anonymous=False)

    guard = Guard()

    try:
        deadline = time.time() + 10.0

        while time.time() < deadline and not rospy.is_shutdown():
            if guard.scan_state is not None and guard.pose_state is not None:
                break
            rospy.sleep(0.1)

        for i in range(3):
            front, pose = guard.check(START_CLEARANCE)
            rospy.sleep(0.12)

        print("FRONT_CLEARANCE_M: {:.3f}".format(front))
        print("SENSOR_PREFLIGHT: PASS")

        if mode == "--check":
            print("DRY_RUN_SUCCESS_NO_MOTOR_COMMAND")
            return 0

        deadline = time.time() + 5.0

        while guard.publisher.get_num_connections() < 1:
            if time.time() > deadline:
                raise RuntimeError("MOTOR_BRIDGE_NOT_CONNECTED")
            rospy.sleep(0.1)

        print("MOTOR_BRIDGE_CONNECTED")
        print("MOTION_DURATION_S: {:.1f}".format(DURATION))
        print("COMMAND_LINEAR: {:.2f}".format(COMMAND_LINEAR))

        confirmation = raw_input(
            "Floor clear, cutoff ready? Type MOVE-0.4: "
        ).strip()

        if confirmation != "MOVE-0.4":
            print("MOTION_CANCELLED")
            return 0

        front, before = guard.check(START_CLEARANCE)
        x0, y0, yaw0 = pose_values(before)

        print("BEFORE: x={:.3f} y={:.3f} yaw={:.2f}".format(
            x0, y0, yaw0
        ))

        command = Twist()
        command.linear.x = COMMAND_LINEAR
        start = time.time()

        print("MOTION_START")

        while time.time() - start < DURATION and not rospy.is_shutdown():
            guard.check(STOP_CLEARANCE)
            guard.publisher.publish(command)
            rospy.sleep(0.08)

        print("MOTION_DURATION_COMPLETED")
        guard.stop()

        rospy.sleep(0.4)
        front_after, after = guard.check(STOP_CLEARANCE)
        x1, y1, yaw1 = pose_values(after)

        print("AFTER: x={:.3f} y={:.3f} yaw={:.2f}".format(
            x1, y1, yaw1
        ))

        print("HECTOR_DISPLACEMENT_M: {:.3f}".format(
            math.hypot(x1 - x0, y1 - y0)
        ))

        print("FRONT_CLEARANCE_AFTER_M: {:.3f}".format(front_after))
        print("FLOOR_TEST_COMPLETE")
        return 0

    finally:
        guard.stop()
        print("ZERO_VELOCITY_SENT")

if __name__ == "__main__":
    try:
        sys.exit(main())
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        print("TEST_INTERRUPTED")
        sys.exit(1)
    except Exception as exc:
        print("TEST_ABORTED:", type(exc).__name__, str(exc))
        sys.exit(1)
