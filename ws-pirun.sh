#!/bin/bash

# chmod +x run_exploration.sh
# ./run_exploration.sh

# Clean up all background processes when Ctrl+C is pressed
trap 'echo "Shutting down all ROS 2 processes..."; kill $(jobs -p) 2>/dev/null; exit' SIGINT SIGTERM

# Set up environment
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle

echo "1/4 Starting Gazebo..."
# sim launcher
# ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py &
ros2
sleep 5

echo "2/4 Starting Cartographer SLAM..."
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True &
sleep 3

echo "3/4 Starting Nav2..."
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=True &
sleep 5

echo "4/4 Starting Frontier Explorer..."
python3 frontier_explorer.py --ros-args -p use_sim_time:=True &

# Keep script running until Ctrl+C
wait
