from __future__ import print_function

import os
import math
import time
import subprocess

import rospy
from geometry_msgs.msg import Twist

import auto_mapping_v6_pilot as v6

v6.START_SURROUND = 0.50

MAX_ACTIONS = 60
MAX_RUNTIME = 600
MAX_CONSECUTIVE_TURNS = 12
MAX_HEADING_DRIFT = 25.0
TURN_DURATION = 0.10
TURN_COMMAND = 0.5
MAX_TURN_ANGLE = 12.0
MIN_TURN_ANGLE = 1.0
SAVE_EVERY = 10

ROOT = "/home/jetbot/cs532_slam"

def save_map(session, suffix):
    path = os.path.join(ROOT, "maps", session + "_" + suffix)

    result = subprocess.call([
        "timeout", "15s",
        "rosrun", "map_server", "map_saver",
        "-f", path, "map:=/map"
    ])

    if result == 0:
        print("MAP_SAVED:", path)
    else:
        print("MAP_SAVE_FAILED:", result)

    return result == 0

def turn(controller, direction):

    scan, before = controller.snapshot()

    if scan[5] < v6.START_SURROUND:
        raise RuntimeError("TURN_CLEARANCE_INSUFFICIENT")

    sign = 1.0 if direction == "L" else -1.0

    cmd = Twist()
    cmd.angular.z = sign * TURN_COMMAND

    started = time.time()
    last_time = started

    try:
        while not rospy.is_shutdown():

            now = time.time()

            if now < last_time or now - last_time > 0.20:
                raise RuntimeError("CONTROL_TIMING_FAILURE")

            last_time = now

            scan, pose = controller.snapshot()

            if scan[5] <= v6.STOP_SURROUND:
                raise RuntimeError("TURN_OBSTACLE_STOP")

            angle = v6.angle_diff(pose[4], before[4])

            if abs(angle) > MAX_TURN_ANGLE:
                raise RuntimeError("TURN_YAW_LIMIT")

            if now - started >= TURN_DURATION:
                break

            controller.pub.publish(cmd)
            time.sleep(v6.CONTROL_PERIOD)

    finally:
        controller.stop()

    time.sleep(1.5)

    scan, after = controller.snapshot()

    angle = v6.angle_diff(after[4], before[4])

    print("TURN_DIRECTION:", direction)
    print("TURN_MEASURED_DEG:", round(angle, 3))

    if scan[5] <= v6.STOP_SURROUND:
        raise RuntimeError("TURN_FINAL_CLEARANCE_LOW")

    if abs(angle) > MAX_TURN_ANGLE:
        raise RuntimeError("TURN_TOO_LARGE")

    if sign * angle < MIN_TURN_ANGLE:
        raise RuntimeError("TURN_DIRECTION_OR_PROGRESS_INVALID")

    return angle

def main():

    if os.environ.get("ROS_MASTER_URI") != "http://localhost:11311":
        raise RuntimeError("WRONG_ROS_MASTER")

    rospy.init_node("cs532_auto_mapping_v6")

    if rospy.get_param("/use_sim_time", False):
        raise RuntimeError("SIM_TIME_NOT_ALLOWED")

    controller = v6.Controller()

    scan, pose = controller.wait_ready()

    print("=== CS532 AUTO MAPPING V6.1 ===")
    print("MAX_ACTIONS:", MAX_ACTIONS)
    print("MAX_RUNTIME:", MAX_RUNTIME)
    print("START_SURROUND:", v6.START_SURROUND)
    print("STOP_SURROUND:", v6.STOP_SURROUND)
    print("CTRL+C TO STOP")

    controller.print_scan(scan)

    if scan[5] < v6.START_SURROUND:
        print("PREFLIGHT_HOLD_INSUFFICIENT_CLEARANCE")
        return

    controller.verify_ros()

    answer = raw_input(
        "Floor clear and cutoff ready? Type AUTO-V61: "
    ).strip()

    if answer != "AUTO-V61":
        print("CANCELLED")
        return

    controller.pub = rospy.Publisher(
        "/cmd_vel", Twist,
        queue_size=1, latch=False
    )

    rospy.on_shutdown(controller.stop)

    session = "auto_mapping_v6_1_" + time.strftime("%Y%m%d_%H%M%S")

    started = time.time()
    completed = 0
    forward_count = 0
    turn_count = 0
    consecutive_turns = 0
    total_distance = 0.0

    chosen_turn = None
    heading_reference = None
    reason = "ACTION_LIMIT"

    try:

        deadline = time.time() + 5

        while controller.pub.get_num_connections() < 1:

            if rospy.is_shutdown() or time.time() > deadline:
                raise RuntimeError("PUBLISHER_NOT_CONNECTED")

            time.sleep(0.05)

        for step in range(MAX_ACTIONS):

            if rospy.is_shutdown():
                reason = "ROS_SHUTDOWN"
                break

            if time.time() - started >= MAX_RUNTIME:
                reason = "TIME_LIMIT"
                break

            controller.verify_ros()

            scan, before = controller.snapshot()

            print("\nSTEP:", step + 1, "/", MAX_ACTIONS)

            controller.print_scan(scan)

            if scan[5] < v6.START_SURROUND:
                reason = "SURROUND_CLEARANCE_INSUFFICIENT"
                break

            if scan[2] >= v6.START_FRONT:

                print("ACTION: FORWARD")

                if heading_reference is None:
                    heading_reference = before[4]

                ok, result = controller.forward()

                scan, after = controller.snapshot()

                distance = math.hypot(
                    after[2] - before[2],
                    after[3] - before[3]
                )

                total_distance += distance

                drift = v6.angle_diff(
                    after[4], heading_reference
                )

                print("HEADING_DRIFT_DEG:", round(drift, 3))
                print("TOTAL_DISTANCE_M:", round(total_distance, 3))

                if abs(drift) > MAX_HEADING_DRIFT:
                    reason = "HEADING_DRIFT_LIMIT"
                    break

                if not ok and result != "EARLY_OBSTACLE_STOP":
                    reason = result
                    break

                forward_count += 1
                consecutive_turns = 0
                chosen_turn = None

            else:

                if consecutive_turns >= MAX_CONSECUTIVE_TURNS:
                    reason = "NO_CLEAR_PATH"
                    break

                if chosen_turn is None:

                    chosen_turn = (
                        "L" if scan[3] >= scan[4] else "R"
                    )

                print("OBSTACLE_AHEAD")
                print("CHOSEN_DIRECTION:", chosen_turn)
                print("ACTION: TURN")

                turn(controller, chosen_turn)

                turn_count += 1
                consecutive_turns += 1
                heading_reference = None

            completed += 1

            if completed % SAVE_EVERY == 0:

                controller.stop()

                saved = save_map(
                    session,
                    "step_{:03d}".format(completed)
                )

                if not saved:
                    reason = "CHECKPOINT_SAVE_FAILED"
                    break

    except KeyboardInterrupt:
        reason = "MANUAL_STOP"

    except Exception as exc:
        reason = str(exc)
        print("AUTO_ERROR:", repr(exc))

    finally:

        controller.stop()

        print("\n=== AUTO MAPPING V6.1 SUMMARY ===")
        print("COMPLETED_ACTIONS:", completed)
        print("FORWARD_ACTIONS:", forward_count)
        print("TURN_ACTIONS:", turn_count)
        print("TOTAL_FORWARD_DISTANCE_M:", round(total_distance, 3))
        print("RUNTIME_S:", round(time.time() - started, 2))
        print("STOP_REASON:", reason)

        try:
            save_map(session, "final")
        except Exception as exc:
            print("MAP_SAVE_ERROR:", repr(exc))

        print("AUTO_MAPPING_V6_FINISHED")

if __name__ == "__main__":
    main()
