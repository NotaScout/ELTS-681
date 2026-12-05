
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

# publish message onece

`
ros2 topic pub --once /my_number std_msgs/msg/Int32 '{data: 42}'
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

`
ros2 topic pub --once /robot_functions std_msgs/msg/String "{data: 'fist'}"
`

`
ros2 topic pub --once /robot_functions std_msgs/msg/String "{data: 'open_palm'}"
`