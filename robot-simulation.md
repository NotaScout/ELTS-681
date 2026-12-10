# to install some stull

`
cd ~/turtlebot3_ws/src/
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git
cd ~/turtlebot3_ws && colcon build --symlink-install
`

# to bringup simulation (all on remote)


`
export TURTLEBOT3_MODEL=waffle
source ~/turtlebot3_ws/install/setup.bash
ros2 launch turtlebot3_manipulation_gazebo gazebo.launch.py
`


# apriltagging setjup

`
sudo apt install ros-humble-apriltag-ros
`

`
ros2 run apriltag_ros apriltag_node --ros-args \
  -r image_rect:=/camera/image_raw \
  -r camera_info:=/camera/camera_info \
  --params-file tags.yaml

`

`
deactivate
source /opt/ros/humble/setup.bash
ros2 run apriltag_ros apriltag_node --ros-args \
  -r image_rect:=/camera/image_raw \
  -r camera_info:=/camera/camera_info \
  --params-file tags.yaml
`
# condensed
`
# 1. Create AprilTag (ID 0) model directory and download texture
mkdir -p ~/.gazebo/models/apriltag_0/materials/{textures,scripts}
wget -q -O ~/.gazebo/models/apriltag_0/materials/textures/tag36_11_00000.png \
  https://githubusercontent.com || \
wget -q -O ~/.gazebo/models/apriltag_0/materials/textures/tag36_11_00000.png \
  https://githubusercontent.com


`
# 1. Delete the placeholder model from Gazebo
ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: 'apriltag_0'}"

# 2. Download the verified tag36h11 ID 0 image from the official AprilRobotics GitHub
wget -O ~/.gazebo/models/apriltag_0/materials/textures/tag36_11_00000.png \
  "https://github.com"

# Verify the file is actually a valid PNG (should say "PNG image data")
file ~/.gazebo/models/apriltag_0/materials/textures/tag36_11_00000.png

# 3. Give the material a fresh name so Gazebo doesn't reuse its cached yellow/black fallback
cat << 'EOF' > ~/.gazebo/models/apriltag_0/materials/scripts/apriltag.material
material AprilTag/Tag0_Fixed
{
  technique
  {
    pass
    {
      lighting off
      texture_unit
      {
        texture tag36_11_00000.png
        filtering none
      }
    }
  }
}
EOF

cat << 'EOF' > ~/.gazebo/models/apriltag_0/model.sdf
<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="apriltag_0">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <geometry><box><size>0.08 0.08 0.002</size></box></geometry>
        <material>
          <script>
            <uri>model://apriltag_0/materials/scripts</uri>
            <uri>model://apriltag_0/materials/textures</uri>
            <name>AprilTag/Tag0_Fixed</name>
          </script>
        </material>
      </visual>
    </link>
  </model>
</sdf>
EOF

# 4. Re-spawn the AprilTag upright below the floating bottle
ros2 run gazebo_ros spawn_entity.py -entity apriltag_0 \
  -file ~/.gazebo/models/apriltag_0/model.sdf \
  -x -1.72 -y -0.50 -z 0.05 -R 0 -P 1.5708 -Y 0

`
# sim bringup
`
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

chmod +x ~/turtlebot3_ws/start_sim.sh
~/turtlebot3_ws/start_sim.sh

`