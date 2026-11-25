from __future__ import print_function

import math
import sys
import time

import rospy
import rosgraph
import tf

from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan

MAX_ACTIONS = 3
FORWARD_DURATION = 0.8
COMMAND_LINEAR = 0.08
START_FRONT = 0.95
EARLY_STOP_FRONT = 0.70
START_SURROUND = 0.60
STOP_SURROUND = 0.45
MAX_YAW_CHANGE = 6.0
SCAN_MAX_AGE = 0.5
POSE_MAX_AGE = 0.8
CONTROL_PERIOD = 0.05

def finite(value):
    return not math.isnan(value) and not math.isinf(value)

def angle_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0

class Controller(object):

    def __init__(self):
        self.scan = None
        self.pose = None
        self.pub = None

        self.listener = tf.TransformListener()

        self.listener.waitForTransform(
            "base_link", "laser",
            rospy.Time(0), rospy.Duration(8)
        )

        trans, rot = self.listener.lookupTransform(
            "base_link", "laser", rospy.Time(0)
        )

        self.tx = trans[0]
        self.ty = trans[1]
        self.yaw = tf.transformations.euler_from_quaternion(rot)[2]

        if abs(abs(self.yaw) - math.pi) > math.radians(10):
            raise RuntimeError("INVALID_LIDAR_YAW")

        if rospy.get_param("/hector_slam/base_frame", "") != "base_link":
            raise RuntimeError("INVALID_HECTOR_FRAME")

        self.scan_sub = rospy.Subscriber(
            "/scan", LaserScan,
            self.on_scan, queue_size=1
        )

        self.pose_sub = rospy.Subscriber(
            "/slam_out_pose", PoseStamped,
            self.on_pose, queue_size=1
        )

    def on_scan(self, msg):

        if msg.header.frame_id.strip("/") != "laser":
            self.scan = None
            return

        if msg.angle_max - msg.angle_min < 5.5:
            self.scan = None
            return

        front = []
        left = []
        right = []
        surrounding = []

        front_bins = [0] * 6
        full_bins = [0] * 12

        for i, r in enumerate(msg.ranges):

            if not finite(r):
                continue

            if not msg.range_min <= r <= msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment + self.yaw
            angle = math.atan2(math.sin(angle), math.cos(angle))
            deg = math.degrees(angle)

            x = self.tx + r * math.cos(angle)
            y = self.ty + r * math.sin(angle)
            distance = math.hypot(x, y)

            surrounding.append(distance)

            index = max(0, min(11, int((deg + 180) / 30)))
            full_bins[index] += 1

            if -30 <= deg <= 30 and x > 0:
                index = max(0, min(5, int((deg + 30) / 10)))
                front_bins[index] += 1
                front.append(x)

            if 10 <= deg <= 60:
                left.append(distance)

            if -60 <= deg <= -10:
                right.append(distance)

        if (
            len(surrounding) < 300
            or len(front) < 10
            or min(front_bins) < 2
            or min(full_bins) < 3
            or not left
            or not right
        ):
            self.scan = None
            return

        self.scan = (
            time.time(),
            msg.header.stamp.to_sec(),
            min(front),
            min(left),
            min(right),
            min(surrounding)
        )

    def on_pose(self, msg):

        if msg.header.frame_id.strip("/") != "map":
            self.pose = None
            return

        p = msg.pose.position
        q = msg.pose.orientation

        values = (p.x, p.y, q.x, q.y, q.z, q.w)

        if not all(finite(v) for v in values):
            self.pose = None
            return

        yaw = math.degrees(math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        ))

        self.pose = (
            time.time(),
            msg.header.stamp.to_sec(),
            p.x,
            p.y,
            yaw
        )

    def snapshot(self):
        scan = self.scan
        pose = self.pose

        if scan is None or pose is None:
            raise RuntimeError("SENSOR_DATA_MISSING")

        now = time.time()

        if not 0 <= now - scan[0] <= SCAN_MAX_AGE:
            raise RuntimeError("SCAN_RECEPTION_STALE")

        if not -0.1 <= now - scan[1] <= 0.5:
            raise RuntimeError("SCAN_TIMESTAMP_STALE")

        if not 0 <= now - pose[0] <= POSE_MAX_AGE:
            raise RuntimeError("POSE_RECEPTION_STALE")

        if not -0.1 <= now - pose[1] <= 1.5:
            raise RuntimeError("POSE_TIMESTAMP_STALE")

        return scan, pose

    def wait_ready(self):

        deadline = time.time() + 10

        while time.time() < deadline and not rospy.is_shutdown():

            try:
                scan, pose = self.snapshot()
                return scan, pose

            except RuntimeError:
                time.sleep(0.1)

        raise RuntimeError("SENSOR_PREFLIGHT_FAILED")

    def verify_ros(self):

        master = rosgraph.Master(rospy.get_name())
        publishers, subscribers, services = master.getSystemState()

        active = dict(publishers).get("/cmd_vel", [])
        allowed = [rospy.get_name()] if self.pub else []

        if any(node not in allowed for node in active):
            raise RuntimeError("OTHER_CMD_VEL_PUBLISHER")

        nodes = dict(subscribers).get("/cmd_vel", [])

        if "/cs532_motor_bridge" not in nodes:
            raise RuntimeError("MOTOR_BRIDGE_NOT_CONNECTED")

    def print_scan(self, scan):
        print("FRONT_M:", round(scan[2], 3))
        print("LEFT_M:", round(scan[3], 3))
        print("RIGHT_M:", round(scan[4], 3))
        print("NEAREST_M:", round(scan[5], 3))

    def stop(self):

        if self.pub is None:
            return

        for _ in range(8):
            try:
                self.pub.publish(Twist())
                time.sleep(0.05)
            except Exception:
                break

    def forward(self):

        scan, before = self.snapshot()

        if scan[2] < START_FRONT or scan[5] < START_SURROUND:
            raise RuntimeError("FORWARD_START_CLEARANCE_INSUFFICIENT")

        cmd = Twist()
        cmd.linear.x = COMMAND_LINEAR

        start = time.time()
        last_time = start
        stop_reason = "DURATION_COMPLETED"
        at_stop = before

        try:
            while not rospy.is_shutdown():

                now = time.time()

                if now < last_time or now - last_time > 0.20:
                    raise RuntimeError("CONTROL_TIMING_FAILURE")

                last_time = now

                scan, pose = self.snapshot()
                at_stop = pose

                if scan[2] <= EARLY_STOP_FRONT:
                    stop_reason = "EARLY_OBSTACLE_STOP"
                    break

                if scan[5] <= STOP_SURROUND:
                    stop_reason = "SURROUND_CLEARANCE_STOP"
                    break

                if abs(angle_diff(pose[4], before[4])) > MAX_YAW_CHANGE:
                    stop_reason = "MOVING_YAW_LIMIT"
                    break

                if now - start >= FORWARD_DURATION:
                    break

                self.pub.publish(cmd)
                time.sleep(CONTROL_PERIOD)

        finally:
            self.stop()

        time.sleep(0.5)

        scan, after = self.snapshot()

        moving_yaw = angle_diff(at_stop[4], before[4])
        stopping_yaw = angle_diff(after[4], at_stop[4])
        total_yaw = angle_diff(after[4], before[4])

        distance = math.hypot(
            after[2] - before[2],
            after[3] - before[3]
        )

        print("FORWARD_DISTANCE_M:", round(distance, 3))
        print("MOVING_YAW_DEG:", round(moving_yaw, 3))
        print("STOPPING_YAW_DEG:", round(stopping_yaw, 3))
        print("TOTAL_YAW_DEG:", round(total_yaw, 3))
        print("SEGMENT_RESULT:", stop_reason)

        self.print_scan(scan)

        if abs(total_yaw) > MAX_YAW_CHANGE:
            return False, "TOTAL_YAW_LIMIT"

        if distance < 0.015 or distance > 0.20:
            return False, "UNEXPECTED_DISPLACEMENT"

        if stop_reason != "DURATION_COMPLETED":
            return False, stop_reason

        return True, stop_reason

def main():

    if len(sys.argv) != 2 or sys.argv[1] not in ("--check", "--run"):
        print("USAGE: auto_mapping_v6_pilot.py --check|--run")
        return

    rospy.init_node("cs532_auto_mapping_v6_pilot")

    if rospy.get_param("/use_sim_time", False):
        raise RuntimeError("SIM_TIME_NOT_ALLOWED")

    controller = Controller()
    scan, pose = controller.wait_ready()

    print("=== V6 PERSISTENT CONTROLLER ===")
    controller.print_scan(scan)

    if scan[2] < START_FRONT or scan[5] < START_SURROUND:
        print("PREFLIGHT_HOLD_INSUFFICIENT_CLEARANCE")
        return

    print("SENSOR_PREFLIGHT: PASS")

    if sys.argv[1] == "--check":
        print("DRY_RUN_SUCCESS_NO_MOTOR_COMMAND")
        return

    controller.verify_ros()

    answer = raw_input(
        "Floor clear and cutoff ready? Type V6-PILOT: "
    ).strip()

    if answer != "V6-PILOT":
        print("CANCELLED")
        return

    controller.pub = rospy.Publisher(
        "/cmd_vel", Twist, queue_size=1, latch=False
    )

    rospy.on_shutdown(controller.stop)

    completed = 0
    reason = "ACTION_LIMIT"

    try:
        deadline = time.time() + 5

        while controller.pub.get_num_connections() < 1:
            if time.time() > deadline:
                raise RuntimeError("PUBLISHER_NOT_CONNECTED")
            time.sleep(0.05)

        for step in range(MAX_ACTIONS):

            controller.verify_ros()
            scan, pose = controller.snapshot()

            print("\nSTEP:", step + 1, "/", MAX_ACTIONS)

            if scan[2] < START_FRONT or scan[5] < START_SURROUND:

                print("EARLY_AVOIDANCE_REQUIRED")
                print(
                    "SUGGESTED_TURN:",
                    "L" if scan[3] >= scan[4] else "R"
                )

                reason = "TURN_VALIDATION_REQUIRED"
                break

            ok, reason = controller.forward()

            if not ok:
                break

            completed += 1

        else:
            reason = "ACTION_LIMIT"

    except KeyboardInterrupt:
        reason = "MANUAL_STOP"

    except Exception as exc:
        reason = "ERROR"
        print("ERROR:", repr(exc))

    finally:
        controller.stop()

        print("\n=== V6 PILOT SUMMARY ===")
        print("COMPLETED_ACTIONS:", completed)
        print("STOP_REASON:", reason)
        print("ZERO_VELOCITY_SENT")
        print("V6_PILOT_FINISHED")

if __name__ == "__main__":
    main()
