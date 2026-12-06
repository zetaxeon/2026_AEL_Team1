#!/usr/bin/env bash
# 모터 0 확인 후 종료 준비 (원본 stop_trial_drive 와 같음). 그다음 launch 터미널에서 Ctrl+C
set -e
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$here/../1205_1710_카메라통합용_original/stop_trial_drive.sh"
