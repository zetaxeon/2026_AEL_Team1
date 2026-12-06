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
# 한 번에 하나만: 이미 떠 있으면 거부 (12/5 브리지 중복으로 3개가 동시에 뜬 일 있음)
exec 9>/tmp/team1_integrated.lock
flock -n 9 || { echo "통합주행이 이미 실행 중 (/tmp/team1_integrated.lock) → 그대로 두고 종료"; exit 1; }
if pgrep -f 'integrated_launch.py|lidar_auto_launch.py' >/dev/null; then echo "다른 주행 launch 가 이미 실행 중 → 종료"; exit 1; fi
# 원본 manual_drive_guard.py(LB 수동)가 상태를 validation/ 에 씀. git 에는 빈 폴더가 없어서 없으면 가드가 죽음
mkdir -p "$orig/validation" "$orig/bags"
python3 "$orig/check_hardware_idle.py"
exec ros2 launch "$here/integrated_launch.py" "$@"
