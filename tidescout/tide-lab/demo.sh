#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 ROS_DOMAIN_ID=95 IGN_PARTITION=tidescout95 ROS_LOCALHOST_ONLY=1
case "$1" in
 sim) exec ros2 launch "$PWD/bringup.launch.py" ;;
 camera) exec ros2 run rqt_image_view rqt_image_view /camera ;;
 gui) exec ign gazebo -g ;;
 loc) exec ros2 launch nav2_bringup localization_launch.py map:="$PWD/harbor.yaml" params_file:="$PWD/localization_retry.yaml" use_sim_time:=true use_composition:=False autostart:=true ;;
 init) exec python3 initial.py ;;
 nav) exec ros2 launch "$PWD/nav2_velocity_route.launch.py" params_file:="$PWD/navigation_rotate_to_heading.yaml" autostart:=true ;;
 view) exec rviz2 -d "$PWD/demo.rviz" --ros-args -p use_sim_time:=true ;;
 mission|gray|burst) exec python3 mission.py "$1" "${2:-base}" ;;
 slam) exec ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file "$PWD/mapping.yaml" -p use_sim_time:=true ;;
 keys) exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r __node:=slam_keyboard -r cmd_vel:=/cmd_vel_manual -p speed:=0.18 -p turn:=0.28 ;;
 save) dir=$(mktemp -d "$PWD/survey-XXXXXX"); exec ros2 run nav2_map_server map_saver_cli -f "$dir/survey" --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0 ;;
 check) for pkg in ros_gz_image ros_gz_bridge robot_state_publisher nav2_bringup slam_toolbox rviz2 teleop_twist_keyboard; do ros2 pkg prefix "$pkg"; done
 command -v ign
 python3 -c 'import numpy,rclpy,nav2_msgs'
 ign sdf -k harbor.sdf ;;
 *) echo "check sim gui camera loc init nav view mission gray | slam keys save"; exit 2 ;;
esac
