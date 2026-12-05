#!/usr/bin/env bash
set -e
trial_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/f1tenth_ws/install/setup.bash"
cd "$trial_root"
exec colcon build --base-paths src --packages-select lane_follow mode_manager gap_follow team1_bringup --symlink-install --executor sequential --allow-overriding gap_follow
