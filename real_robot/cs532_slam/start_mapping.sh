source /opt/ros/melodic/setup.bash
source /home/jetbot/catkin_ws/devel/setup.bash

read -r -p "Nhap chieu cao mat phang quet LiDAR so voi san (cm): " HEIGHT_CM

LASER_Z=$(python3 - "$HEIGHT_CM" <<'PY'
import sys

try:
    height = float(sys.argv[1])
    if not 5.0 <= height <= 60.0:
        raise ValueError("Height must be between 5 and 60 cm")
    print("{:.4f}".format(height / 100.0))
except (ValueError, IndexError) as exc:
    print("INVALID_HEIGHT: {}".format(exc), file=sys.stderr)
    sys.exit(1)
PY
)

if [ -z "$LASER_Z" ]; then
    echo "STOP: INVALID_LIDAR_HEIGHT"
    exit 1
fi

echo "LIDAR_Z_METERS: $LASER_Z"
echo "STARTING_CS532_SLAM"

exec roslaunch /home/jetbot/cs532_slam/launch/hector_waveshare.launch laser_z:="$LASER_Z"
