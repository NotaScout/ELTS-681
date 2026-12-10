#!/bin/bash

# manifest of commands for remote PC

# 1 - AprilTag detection
# 2 - hand / object detection
# 3 - Arm control script(s)


# 1. Source your ROS 2 installation and workspace
# source /opt/ros/humble/setup.bash # Change 'humble' to your ROS 2 distro (e.g., iron, jazzy)
# source ~/ros2_ws/install/setup.bash # Remove or adjust if you don't have a local overlay
source venv/bin/activate
. install/setup.bash
export TURTLEBOT3_MODEL=waffle

# 2. Clean up all background processes when you press Ctrl+C
trap "echo 'Shutting down nodes...'; kill 0" SIGINT

ros2 run apriltag_ros apriltag_node --ros-args \
  -p image_transport:=compressed \
  -p family:=36h11 \
  -p size:=0.16 \
  -r image_rect:=/video_frames \
  -r camera_info:=/video_frames/camera_info &
ros2 run execute_arm_tasks run &
ros2 run tag_alignment run &
ros2 run line_follower run &

# Optional: Wait a second if subsequent nodes depend on the first one starting up
# sleep 2

ros2 run image_detection_object run

# # 4. Start your other nodes in the background (&)
# ros2 run your_package_name your_second_node &
# ros2 launch another_package another_launch.py &

# 5. Keep the script running until Ctrl+C is pressed
wait
