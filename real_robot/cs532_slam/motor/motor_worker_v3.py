import importlib.util
import math
import os
import select
import signal
import sys
import time

SOURCE = "/home/jetbot/jetbot/jetbot/motor.py"
MAX_PWM = 0.14
TIMEOUT = 0.25
MAX_COMMAND_AGE = 0.20

DRY_RUN = "--dry-run" in sys.argv
motors = []
active = False

def release_all():
    global active

    for motor in motors:
        try:
            motor.value = 0.0
            motor._release()
        except Exception as exc:
            print("RELEASE_ERROR:", repr(exc), flush=True)

    if DRY_RUN and active:
        print("DRY_STOP", flush=True)

    active = False

def terminate(signum, frame):
    raise SystemExit(0)

def initialize():
    if DRY_RUN:
        return

    from Adafruit_MotorHAT import Adafruit_MotorHAT

    spec = importlib.util.spec_from_file_location(
        "waveshare_motor", SOURCE
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    driver = Adafruit_MotorHAT(i2c_bus=1)

    motors.append(module.Motor(driver, channel=1))
    motors.append(module.Motor(driver, channel=2))

def apply_command(left, right):
    global active

    if abs(left) < 0.001 and abs(right) < 0.001:
        release_all()
        return

    if DRY_RUN:
        print("DRY_APPLY:", left, right, flush=True)
    else:
        motors[0].value = left
        motors[1].value = right

    active = True

def main():
    initialize()
    release_all()

    fd = sys.stdin.fileno()
    os.set_blocking(fd, False)

    buffer = b""
    last_command = time.monotonic()

    print("SLOW_MOTOR_WORKER_READY", flush=True)
    print("PWM_LIMIT:", MAX_PWM, flush=True)
    print("WATCHDOG_S:", TIMEOUT, flush=True)

    while True:
        if active and time.monotonic() - last_command > TIMEOUT:
            release_all()
            print("WATCHDOG_STOP", flush=True)

        readable, _, _ = select.select([fd], [], [], 0.02)

        if not readable:
            continue

        for _ in range(8):
            try:
                data = os.read(fd, 4096)
            except BlockingIOError:
                break

            if not data:
                print("CONTROL_PIPE_CLOSED", flush=True)
                return

            buffer += data

            if len(buffer) > 4096:
                raise RuntimeError("COMMAND_BACKLOG")

        parts = buffer.split(b"\n")
        buffer = parts[-1]
        lines = parts[:-1]

        if len(buffer) > 128:
            raise RuntimeError("INVALID_COMMAND_BUFFER")

        if not lines:
            continue

        try:
            stamp, left, right = map(float, lines[-1].split())

            if not all(math.isfinite(v) for v in (stamp, left, right)):
                raise ValueError("NONFINITE_COMMAND")

            age = time.time() - stamp

            if age > MAX_COMMAND_AGE or age < -0.05:
                release_all()
                print("STALE_COMMAND_REJECTED", flush=True)
                continue

            left = max(-MAX_PWM, min(MAX_PWM, left))
            right = max(-MAX_PWM, min(MAX_PWM, right))

        except Exception as exc:
            release_all()
            print("INVALID_COMMAND:", repr(exc), flush=True)
            continue

        last_command = time.monotonic()
        apply_command(left, right)

signal.signal(signal.SIGTERM, terminate)
signal.signal(signal.SIGINT, terminate)

try:
    main()
except Exception as exc:
    print("WORKER_ERROR:", repr(exc), flush=True)
    sys.exit(1)
finally:
    release_all()
    print("MOTOR_WORKER_RELEASED", flush=True)
