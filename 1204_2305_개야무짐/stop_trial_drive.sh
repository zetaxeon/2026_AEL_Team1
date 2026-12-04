#!/usr/bin/env bash
set -e
trial_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/f1tenth_ws/install/setup.bash"
source "$HOME/team1_ws/install/setup.bash"
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
exec python3 "$trial_root/stop_trial_drive.py"
