#!/usr/bin/env bash
set -e
trial_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/f1tenth_ws/install/setup.bash"
source "$HOME/team1_ws/install/setup.bash"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MAKEFLAGS=-j1
cd "$trial_root"
python3 verify_frozen_sources.py
exec nice -n 15 colcon build --base-paths src --packages-select gap_follow --symlink-install \
  --executor sequential --allow-overriding gap_follow
