#!/bin/bash
set -e
cd "$HOME/robot_ws"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
CFG="$HOME/robot_ws/install/motor_bridge/share/motor_bridge/config/slam.yaml"
[ -f "$CFG" ] || { echo "Missing SLAM configuration: $CFG"; exit 1; }
[ -f config/nav2_params.yaml ] || exit 1
# Refuse to start on a nonempty robot graph. Run only after stopping existing stack.
NODES=$(timeout 15 ros2 node list --no-daemon)
if echo "$NODES" | grep -E '/(motor_bridge|controller_server|collision_monitor|bt_navigator|map_server|amcl|slam_toolbox|house_explorer|robot_state_publisher|sllidar_node)(/|$)'; then
 echo 'Stop existing robot processes first.'; exit 1
fi
PIDS=()
cleanup(){ trap - EXIT INT TERM; for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done; sleep 3; for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done; wait || true; }
trap cleanup EXIT
trap 'exit 130' INT TERM
start(){ setsid "$@" & PIDS+=("$!"); }
start ros2 run motor_bridge motor_bridge
sleep 3
start ros2 launch robot_description display.launch.py
sleep 3
start ros2 launch sllidar_ros2 sllidar_a1_launch.py
sleep 5
start ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$CFG"
sleep 5
start ros2 launch "$HOME/robot_ws/launch/navigation_no_docking.launch.py" params_file:="$HOME/robot_ws/config/nav2_params.yaml"
echo 'Mapping base stack started. Start dashboard --mode mapping separately. Explorer not started.'
wait
