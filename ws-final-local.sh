#!/bin/bash

# chmod +x run_exploration.sh
# ./run_exploration.sh

# Clean up all background processes when Ctrl+C is pressed
trap 'echo "Shutting down all ROS 2 processes..."; kill $(jobs -p) 2>/dev/null; exit' SIGINT SIGTERM

source venv/bin/activate
. install/setup.bash
export TURTLEBOT3_MODEL=waffle


ros2 run image_detection_object run & 

wait