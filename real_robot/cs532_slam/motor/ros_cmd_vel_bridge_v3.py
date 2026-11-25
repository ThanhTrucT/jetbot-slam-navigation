from __future__ import print_function

import math
import os
import fcntl
import subprocess
import threading
import time

import rospy
from geometry_msgs.msg import Twist

WORKER_PATH = "/home/jetbot/cs532_slam/motor/motor_worker_v3.py"

MAX_LINEAR = 0.08
MAX_ANGULAR = 0.5

FORWARD_PWM = 0.14
TURN_PWM = 0.12

LEFT_SIGN = int(os.environ.get("CS532_LEFT_SIGN", "1"))
RIGHT_SIGN = int(os.environ.get("CS532_RIGHT_SIGN", "1"))

worker = None
lock = threading.Lock()

def clamp(v, limit):
    return max(-limit, min(limit, v))

def send_command(left, right):
    if worker is None or worker.poll() is not None:
        raise RuntimeError("WORKER_UNAVAILABLE")

    command = "{:.6f} {:.4f} {:.4f}\n".format(
        time.time(), left, right
    ).encode("ascii")

    written = os.write(worker.stdin.fileno(), command)

    if written != len(command):
        raise RuntimeError("INCOMPLETE_COMMAND")

def on_velocity(msg):
    linear = msg.linear.x
    angular = msg.angular.z

    valid = not any(
        math.isnan(v) or math.isinf(v)
        for v in (linear, angular)
    )

    left = 0.0
    right = 0.0

    if valid:
        linear = clamp(linear, MAX_LINEAR)
        angular = clamp(angular, MAX_ANGULAR)

        if abs(linear) > 0.001 and abs(angular) > 0.001:
            rospy.logwarn("Combined motion rejected in slow mapping")

        elif abs(linear) > 0.001:
            pwm = FORWARD_PWM * linear / MAX_LINEAR
            left = pwm
            right = pwm

        elif abs(angular) > 0.001:
            pwm = TURN_PWM * angular / MAX_ANGULAR
            left = -pwm
            right = pwm

    try:
        with lock:
            if worker is None:
                return

            send_command(
                left * LEFT_SIGN,
                right * RIGHT_SIGN
            )

    except Exception as exc:
        rospy.logerr("Motor communication failure: %s", str(exc))
        rospy.signal_shutdown("Motor communication failure")

def shutdown_worker():
    global worker

    with lock:
        current = worker

        if current is None:
            return

        try:
            send_command(0.0, 0.0)
        except Exception:
            pass

        worker = None

        try:
            current.stdin.close()
        except Exception:
            pass

    for _ in range(10):
        if current.poll() is not None:
            return

        time.sleep(0.05)

    if current.poll() is None:
        current.terminate()

def main():
    global worker

    if LEFT_SIGN not in (-1, 1) or RIGHT_SIGN not in (-1, 1):
        raise RuntimeError("INVALID_MOTOR_SIGN")

    answer = raw_input(
        "Floor clear and physical cutoff ready? Type ARM-V3: "
    ).strip()

    if answer != "ARM-V3":
        print("MOTOR_BRIDGE_CANCELLED")
        return

    rospy.init_node("cs532_motor_bridge", anonymous=False)

    if rospy.get_param("/use_sim_time", False):
        raise RuntimeError("LIVE_MOTOR_DISABLED_DURING_SIM_TIME")

    worker = subprocess.Popen(
        ["/usr/bin/python3", WORKER_PATH],
        stdin=subprocess.PIPE,
        bufsize=0
    )

    fd = worker.stdin.fileno()

    flags = fcntl.fcntl(fd, fcntl.F_GETFL)
    fcntl.fcntl(fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)

    rospy.on_shutdown(shutdown_worker)

    rospy.Subscriber(
        "/cmd_vel",
        Twist,
        on_velocity,
        queue_size=1,
        tcp_nodelay=True
    )

    rospy.loginfo("CS532 SLOW MOTOR BRIDGE V3")
    rospy.loginfo("FORWARD_PWM: %.3f", FORWARD_PWM)
    rospy.loginfo("TURN_PWM: %.3f", TURN_PWM)
    rospy.loginfo("WATCHDOG_S: 0.25")

    rospy.spin()

try:
    main()
except KeyboardInterrupt:
    pass
finally:
    shutdown_worker()
