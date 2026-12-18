#!/usr/bin/env bash
# UI reads this trial controller only and never publishes vehicle commands.
set -e
trial_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/f1tenth_ws/install/setup.bash"
source "$HOME/team1_ws/install/setup.bash"
source "$trial_root/install/local_setup.bash"
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
exec ros2 run lidar_tuning lidar_tuning_ui \
  --runtime-root "$trial_root" \
  --version-registry "$trial_root/code_versions.json" --default-version unified \
  --target-node /corner_trial/gap_follow \
  --servo-config "$trial_root/team1_bringup/config/manual_10kph_vesc.yaml" \
  --profiles-dir "$trial_root/profiles" \
  --odom-topic /odom --joy-topic /joy --port 8765
