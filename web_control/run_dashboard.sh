#!/bin/bash
set -e
cd "$HOME/robot_ws"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
# Only the web dashboard needs LAN connectivity; ROS stays local to the Pi.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec python3 web_control/robot_web.py --bind 0.0.0.0 --max-rpm 200 --tls-cert web_control/robot.crt --tls-key web_control/robot.key
