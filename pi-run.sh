#!/bin/bash

# manifest of commands for Raspberry pi (robot)

# 1 - Image publisher
# 2 - command subscriber (movement)
# 3 - command subscriber (arm)
# 4 - SLAM publisher


# 1. Source your ROS 2 installation and workspace
# source /opt/ros/humble/setup.bash # Change 'humble' to your ROS 2 distro (e.g., iron, jazzy)
# source ~/ros2_ws/install/setup.bash # Remove or adjust if you don't have a local overlay
source .venv/bin/activate

# 2. Clean up all background processes when you press Ctrl+C
trap "echo 'Shutting down nodes...'; kill 0" SIGINT

ros2 run image_publisher run

# 5. Keep the script running until Ctrl+C is pressed
wait
