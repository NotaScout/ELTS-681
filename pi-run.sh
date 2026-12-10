#!/bin/bash

# manifest of commands for Raspberry pi (robot)

# 1 - Image publisher
# 2 - command subscriber (movement)
# 3 - command subscriber (arm)
# 4 - SLAM publisher

# Only activate .venv if your nodes strictly require venv packages AND it was built with --system-site-packages
source .venv/bin/activate
. install/setup.bash
# 2. Clean up all child processes cleanly on Ctrl+C
trap 'echo "Shutting down nodes..."; kill $(jobs -p) 2>/dev/null; exit' SIGINT SIGTERM

# 3. Start hardware bringup first and wait for ros2_control to initialize
ros2 launch turtlebot3_manipulation_bringup hardware.launch.py &
sleep 6

# 4. Start MoveIt and wait for /move_action server to come online
# ros2 launch turtlebot3_manipulation_moveit_config move_group.launch.py &
# sleep 8

# 5. Start your custom nodes
ros2 run image_publisher run &
# ros2 run apriltag_ros apriltag_node --ros-args \
#   -p image_transport:=compressed \
#   -p family:=36h11 \
#   -p size:=0.16 \
#   -r image_rect:=/video_frames \
#   -r camera_info:=/video_frames/camera_info &
# ros2 run execute_arm_tasks run &
# ros2 run tag_alignment run &
# ros2 run line_follower run &

# 6. Keep script alive until Ctrl+C
wait
