#!/usr/bin/env bash

source /opt/ros/melodic/setup.bash
source /home/jetbot/catkin_ws/devel/setup.bash

ROOT=/home/jetbot/cs532_slam
mkdir -p "$ROOT/maps"

echo "=================================="
echo "   CS532 JETBOT GUIDED SLAM"
echo "=================================="

while true; do
    echo
    echo "F = Forward 0.4 seconds"
    echo "L = Turn left 0.2 seconds"
    echo "R = Turn right 0.2 seconds"
    echo "S = Save current map"
    echo "Q = Quit"
    echo

    read -r -p "Choose action: " ACTION || break

    case "$ACTION" in
        F|f)
            python "$ROOT/floor_motion_test.py" --check &&
            python "$ROOT/floor_motion_test.py" --run
            ;;
        L|l)
            python "$ROOT/floor_turn_test.py" --check &&
            python "$ROOT/floor_turn_test.py" --run
            ;;
        R|r)
            python "$ROOT/floor_turn_right.py" --check &&
            python "$ROOT/floor_turn_right.py" --run
            ;;
        S|s)
            NAME="$ROOT/maps/hector_guided_$(date +%Y%m%d_%H%M%S)"
            rosrun map_server map_saver -f "$NAME" map:=/map
            echo "MAP_SAVED: $NAME"
            ;;
        Q|q)
            echo "GUIDED_MAPPING_FINISHED"
            break
            ;;
        *)
            echo "INVALID_ACTION"
            ;;
    esac
done
