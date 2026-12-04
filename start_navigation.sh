
#!/bin/bash

set -e

cd "$HOME/robot_ws"

source /opt/ros/jazzy/setup.bash
source install/setup.bash

MAP="$HOME/maps/map_1202_0805.yaml"
RVIZ_CONFIG="$HOME/robot_ws/config/navigation.rviz"
NAV_CONFIG="$HOME/robot_ws/config/nav2_navigation.yaml"
AMCL_CONFIG="$HOME/robot_ws/config/amcl.yaml"

# Check required configuration files
for FILE in "$MAP" "$RVIZ_CONFIG" "$NAV_CONFIG" "$AMCL_CONFIG"; do
    if [ ! -f "$FILE" ]; then
        echo "ERROR: File not found: $FILE"
        exit 1
    fi
done

# Function to open a new terminal
open_terminal() {
    local TITLE="$1"
    local COMMAND="$2"

    if command -v xfce4-terminal >/dev/null; then
        xfce4-terminal --title="$TITLE" \
            --execute bash -c "$COMMAND; exec bash" &
    elif command -v gnome-terminal >/dev/null; then
        gnome-terminal --title="$TITLE" \
            -- bash -c "$COMMAND; exec bash" &
    else
        echo "ERROR: No supported terminal found."
        exit 1
    fi
}

# Function to activate lifecycle nodes
activate_node() {
    local NODE="$1"
    local RESULT

    echo "Configuring $NODE..."

    RESULT=$(timeout 45s ros2 service call \
        "/$NODE/change_state" \
        lifecycle_msgs/srv/ChangeState \
        "{transition: {id: 1}}")

    echo "$RESULT"

    if ! echo "$RESULT" | grep -q "success=True"; then
        echo "ERROR: Configuration failed."
        exit 1
    fi

    echo "Activating $NODE..."

    RESULT=$(timeout 45s ros2 service call \
        "/$NODE/change_state" \
        lifecycle_msgs/srv/ChangeState \
        "{transition: {id: 3}}")

    echo "$RESULT"

    if ! echo "$RESULT" | grep -q "success=True"; then
        echo "ERROR: Activation failed."
        exit 1
    fi
}

echo "================================="
echo " AUTONOMOUS NAVIGATION SYSTEM"
echo "================================="

# Check for existing ROS nodes
echo "Checking existing ROS nodes..."
ros2 node list


# Terminal 1: Map Server
open_terminal "1 - Map Server" \
"ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$MAP -p use_sim_time:=false"

sleep 5

activate_node map_server

# Terminal 2: Motor Bridge
open_terminal "2 - Motor Bridge" \
"ros2 run motor_bridge motor_bridge --ros-args -p min_rpm:=25.0 -p allow_min_rpm_boost:=false"

sleep 3

# Terminal 3: Robot Description
open_terminal "3 - Robot Description" \
"ros2 launch robot_description display.launch.py"

sleep 3

# Terminal 4: LiDAR
open_terminal "4 - LiDAR" \
"ros2 launch sllidar_ros2 sllidar_a1_launch.py"

sleep 5

# Terminal 5: AMCL
open_terminal "5 - AMCL Localization" \
"ros2 run nav2_amcl amcl --ros-args --params-file $AMCL_CONFIG"

sleep 5

activate_node amcl

# Terminal 6: RViz
open_terminal "6 - RViz" \
"rviz2 -d $RVIZ_CONFIG"

echo ""
echo "Set the initial position using 2D Pose Estimate."
echo "Verify that the LiDAR points align with the map."
echo ""

# Terminal 7: Nav2
open_terminal "7 - Nav2 Navigation" \
"ros2 launch launch/navigation_no_docking.launch.py params_file:=$NAV_CONFIG"

sleep 12

# Terminal 8: Localization Monitor
open_terminal "8 - Localization Monitor" \
"python3 src/motor_bridge/motor_bridge/localization_monitor.py"

echo ""
echo "================================="
echo " NAVIGATION STARTUP COMPLETE"
echo "================================="
echo "Verify Nav2 is active before sending goals."
