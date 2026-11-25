from __future__ import print_function
import math
import sys
import time

import rospy
import tf
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid

DURATION = 0.2
ANGULAR_COMMAND = -0.5
START_CLEARANCE = 0.450
STOP_CLEARANCE = 0.350

class Monitor(object):
    def __init__(self):
        self.scan = None
        self.pose = None

        listener = tf.TransformListener()
        listener.waitForTransform(
            "base_link", "laser", rospy.Time(0), rospy.Duration(8)
        )
        trans, rot = listener.lookupTransform(
            "base_link", "laser", rospy.Time(0)
        )
        yaw = tf.transformations.euler_from_quaternion(rot)[2]

        print("LASER_YAW_DEG: {:.2f}".format(math.degrees(yaw)))

        if abs(abs(yaw) - math.pi) > math.radians(10):
            raise RuntimeError("LIDAR_TF_NOT_CALIBRATED")

        if rospy.get_param("/hector_slam/base_frame", "") != "base_link":
            raise RuntimeError("HECTOR_FRAME_MISMATCH")

        self.pub = rospy.Publisher(
            "/cmd_vel", Twist, queue_size=1, latch=False
        )
        rospy.Subscriber("/scan", LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber(
            "/slam_out_pose", PoseStamped, self.on_pose, queue_size=1
        )

    def on_scan(self, msg):
        if msg.header.frame_id != "laser":
            self.scan = None
            return

        if msg.angle_max - msg.angle_min < 5.5:
            self.scan = None
            return

        distances = [
            r for r in msg.ranges
            if not math.isnan(r) and not math.isinf(r)
            and msg.range_min <= r <= msg.range_max
        ]

        self.scan = (
            time.time(),
            msg.header.stamp.to_sec(),
            len(distances),
            min(distances) if distances else None
        )

    def on_pose(self, msg):
        self.pose = (time.time(), msg.header.stamp.to_sec(), msg)

    def check(self, minimum):
        now = time.time()

        if self.scan is None or self.pose is None:
            raise RuntimeError("SENSOR_DATA_MISSING")

        received, stamped, count, clearance = self.scan
        pose_received, pose_stamped, pose = self.pose

        if now - received > 0.5 or abs(now - stamped) > 1.0:
            raise RuntimeError("LIDAR_DATA_STALE")

        if now - pose_received > 0.8 or abs(now - pose_stamped) > 1.5:
            raise RuntimeError("HECTOR_POSE_STALE")

        if count < 300 or clearance is None:
            raise RuntimeError("INSUFFICIENT_SCAN_POINTS")

        if clearance <= minimum:
            raise RuntimeError(
                "SURROUNDING_OBSTACLE_{:.3f}m".format(clearance)
            )

        return clearance, pose.pose

    def stop(self):
        for i in range(8):
            try:
                self.pub.publish(Twist())
                time.sleep(0.05)
            except Exception:
                break

def yaw_deg(pose):
    q = pose.orientation
    angle = math.atan2(
        2 * (q.w * q.z + q.x * q.y),
        1 - 2 * (q.y * q.y + q.z * q.z)
    )
    return math.degrees(angle)

def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ("--check", "--run"):
        print("USAGE: python floor_turn_test.py --check|--run")
        return 2

    rospy.init_node("cs532_floor_turn_test", anonymous=False)
    monitor = Monitor()

    try:
        deadline = time.time() + 10

        while time.time() < deadline:
            if monitor.scan is not None and monitor.pose is not None:
                break
            time.sleep(0.1)

        clearance, pose = monitor.check(START_CLEARANCE)

        print("SURROUNDING_CLEARANCE_M: {:.3f}".format(clearance))
        print("SENSOR_PREFLIGHT: PASS")

        if sys.argv[1] == "--check":
            print("DRY_RUN_SUCCESS_NO_MOTOR_COMMAND")
            return 0

        deadline = time.time() + 5

        while monitor.pub.get_num_connections() < 1:
            if time.time() > deadline:
                raise RuntimeError("MOTOR_BRIDGE_NOT_CONNECTED")
            time.sleep(0.1)

        print("MOTOR_BRIDGE_CONNECTED")
        print("TURN_DURATION_S:", DURATION)
        print("ANGULAR_COMMAND:", ANGULAR_COMMAND)

        answer = raw_input(
            "Floor clear, cutoff ready? Type TURN-R-0.2: "
        ).strip()

        if answer != "TURN-R-0.2":
            print("TURN_CANCELLED")
            return 0

        clearance, before = monitor.check(START_CLEARANCE)
        print("BEFORE_YAW_DEG: {:.2f}".format(yaw_deg(before)))

        cmd = Twist()
        cmd.angular.z = ANGULAR_COMMAND

        start = time.time()
        print("TURN_START")

        while time.time() - start < DURATION and not rospy.is_shutdown():
            monitor.check(STOP_CLEARANCE)
            monitor.pub.publish(cmd)
            time.sleep(0.08)

        monitor.stop()
        print("TURN_STOPPED")

        time.sleep(1.5)
        clearance, after = monitor.check(STOP_CLEARANCE)

        a = math.radians(yaw_deg(before))
        b = math.radians(yaw_deg(after))
        delta = math.atan2(math.sin(b-a), math.cos(b-a))

        print("AFTER_YAW_DEG: {:.2f}".format(yaw_deg(after)))
        print("HECTOR_TURN_DEG: {:.2f}".format(math.degrees(delta)))
        print("SURROUNDING_CLEARANCE_AFTER_M: {:.3f}".format(clearance))
        print("TURN_TEST_COMPLETE")
        return 0

    finally:
        monitor.stop()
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
