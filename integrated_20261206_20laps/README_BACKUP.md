# 2026-12-06 20바퀴 완주 통합본 백업 스냅샷

- **백업 시점**: 2026-12-06 00:19 (20바퀴 연속 완주 직후 상태, 12/6 오후 추가 수정 전 원본)
- **구성**:
  - `1205_통합주행/`: 통합 런치, 카메라 차선 추종(`camera/`), 라이다 설정(`lidar/`), 모드 전환(`switch/`), 공통(`common/`)
  - `ros2_ws_src/`: 수정된 `gap_follow` 패키지(개방 전방 emergency stop 수정 + 정지 데드락 `0.6 m/s` 하한 수정 포함), `team1_bringup`, `lidar_tuning`, `sim_tools`
  - `tuning_site/`: 실시간 카메라 속도 패널 포함 웹 튜닝 사이트 + `profiles/ros/1206_0013_가속제한풀음.yaml`, `1206_0019_가속제한풀음_20바퀴완주.yaml`
  - `run/live_monitor.py`: 실시간 ROS2 주행 모니터
