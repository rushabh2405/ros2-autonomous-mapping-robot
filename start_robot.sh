
#!/bin/bash
# Usage:  ./start_robot.sh       -> explorer in PREVIEW (no driving)
#         ./start_robot.sh drive -> explorer drives autonomously (mapping)
# Press Ctrl+C ONCE: saves the map (image + SLAM session) to ~/maps, then stops everything.
# Robot programs run under setsid so Ctrl+C reaches only the explorer; SLAM stays alive to be saved.

source /opt/ros/jazzy/setup.bash
cd ~/robot_ws
colcon build --packages-select motor_bridge --symlink-install || exit 1
source install/setup.bash
LOG=~/robot_logs; mkdir -p $LOG

# Clean up programs left running from a previous run.
if pgrep -f -- "--ros-args" >/dev/null; then
  echo "Cleaning up robot programs left from a previous run..."
  pkill -f -- "--ros-args"; pkill -f "ros2 (launch|run)"; sleep 3
  pkill -9 -f -- "--ros-args"; pkill -9 -f "ros2 (launch|run)"
fi

stop_all() {
  echo "Stopping all..."
  G=$(jobs -p)
  for p in $G; do kill -TERM -- -$p 2>/dev/null; done
  sleep 5
  for p in $G; do kill -KILL -- -$p 2>/dev/null; done
  wait
}

save_and_stop() {
  N=$HOME/maps/map_$(date +%m%d_%H%M); mkdir -p $HOME/maps
  echo "Saving map to $N ..."
  timeout 20 ros2 run nav2_map_server map_saver_cli -f $N --ros-args -p save_map_timeout:=10.0
  timeout 15 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$N'}"
  ls $N.* 2>/dev/null
  stop_all
}

MODE=$1
trap 'save_and_stop' EXIT

echo "[1/6] motor bridge"; setsid ros2 run motor_bridge motor_bridge > $LOG/motor.log 2>&1 & sleep 3

echo "[2/6] robot model"; setsid ros2 launch robot_description display.launch.py > $LOG/urdf.log 2>&1 & sleep 3

echo "[3/6] lidar"; setsid ros2 launch sllidar_ros2 sllidar_a1_launch.py > $LOG/lidar.log 2>&1 & sleep 5

CFG=$HOME/robot_ws/install/motor_bridge/share/motor_bridge/config

echo "[4/6] slam (mapping)"
setsid ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$CFG/slam.yaml > $LOG/slam.log 2>&1 & sleep 5

echo "[5/6] nav2"
setsid ros2 launch ~/robot_ws/launch/navigation_no_docking.launch.py \
  params_file:=$HOME/robot_ws/config/nav2_params.yaml > $LOG/nav2.log 2>&1 & sleep 12

if [ "$MODE" = "drive" ]; then
  echo "[6/6] explorer: AUTONOMOUS"
  ros2 run motor_bridge explorer --ros-args -p enable_navigation:=true
else
  echo "[6/6] explorer: PREVIEW"
  ros2 run motor_bridge explorer
fi
