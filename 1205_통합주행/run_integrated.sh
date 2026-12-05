#!/usr/bin/env bash
# 1205 통합주행 실행.  bash run_integrated.sh [mode:=auto|vision|lidar] [camera_driver:=false] [record:=false]
# 처음 한 번: bash ../1205_1710_카메라통합용_original/build_trial.sh  (라이다 gap_follow 빌드)
set -e
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
orig="$here/../1205_1710_카메라통합용_original"
source /opt/ros/humble/setup.bash
source "$HOME/f1tenth_ws/install/setup.bash"
source "$HOME/team1_ws/install/setup.bash"
source "$orig/install/local_setup.bash"
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 AEL_DRIVE_MODE=lidar_auto
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
[ -f "$here/camera/camera_driver.yaml" ] || { echo "camera/camera_driver.yaml 없음 (카메라 드라이버 설정)"; exit 1; }
python3 "$orig/check_hardware_idle.py"
exec ros2 launch "$here/integrated_launch.py" "$@"
