#!/bin/bash

# chmod +x run_exploration.sh
# ./run_exploration.sh

# Clean up all background processes when Ctrl+C is pressed
trap 'echo "Shutting down all ROS 2 processes..."; kill $(jobs -p) 2>/dev/null; exit' SIGINT SIGTERM

source .venv/bin/activate
. install/setup.bash
# Set up environment

export TURTLEBOT3_MODEL=waffle

echo "1/4 Starting Environment..."
# sim launcher
# ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py &
ros2 launch turtlebot3_manipulation_bringup hardware.launch.py &
sleep 5

#imgpub and abriltag dets
ros2 run image_publisher run &
ros2 run apriltag_ros apriltag_node --ros-args \
  -p image_transport:=compressed \
  -p family:=36h11 \
  -p size:=0.16 \
  -r image_rect:=/video_frames \
  -r camera_info:=/video_frames/camera_info &

# echo "2/4 Starting Cartographer SLAM..."
# ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=False &
# sleep 3

echo "3/4 Starting Nav2..."
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=False &
sleep 5

echo "4/4 Starting Frontier Explorer..."
python3 frontier_explorer.py --ros-args -p use_sim_time:=False &

# Keep script running until Ctrl+C
wait
