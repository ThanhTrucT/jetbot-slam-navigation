import math
import rospy
import tf
from sensor_msgs.msg import LaserScan

rospy.init_node("cs532_base_front_test", anonymous=True)

listener = tf.TransformListener()
listener.waitForTransform("base_link", "laser", rospy.Time(0), rospy.Duration(10))
translation, rotation = listener.lookupTransform("base_link", "laser", rospy.Time(0))
yaw = tf.transformations.euler_from_quaternion(rotation)[2]

print("=== CS532 BASE FRAME DIRECTION TEST ===")
print("LASER_YAW_DEG: {:.2f}".format(math.degrees(yaw)))

def median(values):
    if not values:
        return None
    values = sorted(values)
    return values[len(values) // 2]

def measure():
    front = []
    back = []

    for _ in range(7):
        scan = rospy.wait_for_message("/scan", LaserScan, timeout=10)
        front_points = []
        back_points = []

        for i, distance in enumerate(scan.ranges):
            if math.isnan(distance) or math.isinf(distance):
                continue
            if distance < scan.range_min or distance > scan.range_max:
                continue

            angle = scan.angle_min + i * scan.angle_increment + yaw
            angle = math.atan2(math.sin(angle), math.cos(angle))

            if abs(angle) <= math.radians(10):
                front_points.append(distance)

            if abs(abs(angle) - math.pi) <= math.radians(10):
                back_points.append(distance)

        if front_points:
            front.append(min(front_points))
        if back_points:
            back.append(min(back_points))

    return median(front), median(back)

def fmt(value):
    return "UNKNOWN" if value is None else "{:.3f} m".format(value)

before = measure()
print("BEFORE_FRONT:", fmt(before[0]))
print("BEFORE_BACK:", fmt(before[1]))

raw_input("Place cardboard in front of JetBot, then press Enter: ")

rospy.sleep(1.0)

after = measure()
print("AFTER_FRONT:", fmt(after[0]))
print("AFTER_BACK:", fmt(after[1]))

if before[0] is not None and after[0] is not None:
    change = before[0] - after[0]
    print("FRONT_DISTANCE_DECREASE_M: {:.3f}".format(change))
    if change > 0.30 and 0.30 <= after[0] <= 1.20:
        print("BASE_FRONT_TEST: PASS_CANDIDATE")
    else:
        print("BASE_FRONT_TEST: NOT_CONFIRMED")
else:
    print("BASE_FRONT_TEST: INSUFFICIENT_DATA")
