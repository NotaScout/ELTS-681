
packaging documentation
https://docs.ros.org/en/eloquent/Tutorials/Writing-A-Simple-Py-Publisher-And-Subscriber.html#create-a-package

# use these to refresh (& apply the WIFI config)
`sudo netplan --debug try
sudo netplan apply`

# build packages (activate venv)
`
colcon build
`
# local PC
`
sudo apt install ros-humble-image-transport-plugins`

# command to enable thing

`
export TURTLEBOT3_MODEL=waffle
`
# Pkill camera
`
fuser -v /dev/video*
`
`
kill -9 <PID>
`

# run image publisher 

# pi side
1
`. install/setup.bash`
2
`ros2 run image_publisher run`

# other stuff that can go wrong

_ARRAY_API not found: 
`
pip uninstall numpy
pip install "numpy<2"
`



# manipulation
# ENSURE you do not have your venv activated for this!! it is a pita to unfk

`
sudo apt install ros-humble-dynamixel-sdk ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-gripper-controllers ros-humble-moveit*
cd ~/turtlebot3_ws/src/
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_manipulation.git
cd ~/turtlebot3_ws && colcon build --symlink-install
`

% PI
`
export OPENCR_PORT=/dev/ttyACM0
export OPENCR_MODEL=turtlebot3_manipulation
rm -rf ./opencr_update.tar.bz2
wget https://github.com/ROBOTIS-GIT/OpenCR-Binaries/raw/master/turtlebot3/ROS2/latest/opencr_update.tar.bz2
tar -xvf opencr_update.tar.bz2
cd ./opencr_update
./update.sh $OPENCR_PORT $OPENCR_MODEL.opencr

`


# Local
deactivate
cd ~/turtlebot3_ws/src/
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git
cd ~/turtlebot3_ws && colcon build --symlink-install
`

# pi side 

`
pkill -9 -f ros2 || true
ls -l /dev/ttyACM* /dev/ttyUSB*
sudo chmod a+rw /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true
export ROS_DOMAIN_ID=0
ros2 launch turtlebot3_manipulation_bringup hardware.launch.py
`
`
ros2 launch turtlebot3_manipulation_bringup hardware.launch.py
ros2 launch turtlebot3_manipulation_moveit_config moveit_core.launch.py
ros2 launch turtlebot3_manipulation_moveit_config servo.launch.py
ros2 run turtlebot3_manipulation_teleop turtlebot3_manipulation_teleop
`
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
`

`
ros2 launch turtlebot3_manipulation_moveit_config servo.launch.py
`

`
sudo apt update
sudo apt install ros-humble-moveit-servo
`

# april tag detector
`
ros2 run apriltag_ros apriltag_node --ros-args \
  -p image_transport:=compressed \
  -p family:=36h11 \
  -p size:=0.16 \
  -r image_rect:=/video_frames \
  -r camera_info:=/video_frames/camera_info


`

`
#subscriber
ros2 topic echo /detections
`