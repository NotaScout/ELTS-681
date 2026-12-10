cat << 'EOF' > ~/turtlebot3_ws/start_sim.sh
#!/bin/bash
set -e

# 1. Ensure system Python is used instead of any active virtualenv
if [[ -n "$VIRTUAL_ENV" ]]; then
    echo "Deactivating virtual environment: $VIRTUAL_ENV"
    PATH=$(echo "$PATH" | sed -e "s|$VIRTUAL_ENV/bin:||g")
    unset VIRTUAL_ENV
fi

# 2. Source ROS 2 Humble and your TurtleBot3 workspace
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi

# 3. Clean up any lingering Gazebo processes
echo "Cleaning up any existing Gazebo processes..."
killall -9 gzserver gzclient 2>/dev/null || true
sleep 1

# 4. Launch Gazebo with TurtleBot3 Manipulation in the background
echo "Starting TurtleBot3 Manipulation Gazebo simulation..."
ros2 launch turtlebot3_manipulation_gazebo gazebo.launch.py &
GAZEBO_LAUNCH_PID=$!

# Ensure background launch is terminated when this script exits (Ctrl+C)
trap "echo 'Shutting down simulation...'; kill $GAZEBO_LAUNCH_PID 2>/dev/null; killall -9 gzserver gzclient 2>/dev/null" EXIT

# 5. Wait until Gazebo's /spawn_entity service is ready
echo "Waiting for Gazebo /spawn_entity service..."
until ros2 service list 2>/dev/null | grep -q "/spawn_entity"; do
    sleep 1
done
sleep 2

# 6. Spawn the upright AprilTag (ID 0) in front of the robot
echo "Spawning AprilTag (tag_0)..."
ros2 run gazebo_ros spawn_entity.py \
  -entity apriltag_0 \
  -file ~/.gazebo/models/apriltag_0/model.sdf \
  -x -1.72 -y -0.50 -z 0.05 -R 0 -P 1.5708 -Y 0

# 7. Spawn the floating fake bottle directly above the AprilTag
echo "Spawning floating fake_bottle above tag_0..."
ros2 run gazebo_ros spawn_entity.py \
  -entity fake_bottle \
  -file ~/.gazebo/models/fake_bottle/model.sdf \
  -x -1.72 -y -0.50 -z 0.18

echo "=========================================="
echo "Simulation ready! Press Ctrl+C to stop."
echo "=========================================="

# Keep script running so Ctrl+C cleanly closes Gazebo
wait $GAZEBO_LAUNCH_PID
EOF
