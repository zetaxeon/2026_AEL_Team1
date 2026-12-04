#!/usr/bin/env bash
set -e
trial_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/f1tenth_ws/install/setup.bash"
source "$HOME/team1_ws/install/setup.bash"
source "$trial_root/install/local_setup.bash"
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 AEL_DRIVE_MODE=lidar_auto
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 "$trial_root/check_hardware_idle.py"
exec ros2 launch "$trial_root/lidar_auto_launch.py"
