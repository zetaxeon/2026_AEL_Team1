# 통합주행 히스테리시스 완성본 백업 (2026-12-11 00:26 KST)

## 주요 변경 및 확정 사항
- **라이다 히스테리시스 주행기 (`gap_follow/core.py`, `gap_follow_node.py`)**:
  - `gap_hyst_bonus = 0.22` (직전 선택 갭 ±25° 이내 +22% 가중치, `0.0` 설정 시 개야무짐 원본과 100% 동일)
  - 튜닝 사이트에서 실시간 전환 가능 (`개야무짐 원본 OFF` ↔ `히스테리시스 ON +22%`)
- **모드 전환기 (`switch/switch_logic.py`, `switch/mode_manager_node.py`)**:
  - `VISION → LIDAR` 전환 시 정측면 양쪽 벽 모두 `< 1.3 m` 조건으로 로비 바깥 ±20° 꺾임 원천 차단
  - 덕트 입구 깔때기 진입 시 조향 `0.0°`, 속도 **`1.15 m/s`** 직진 진입 (감속/모터 멈칫 제거)
  - `LIDAR → VISION` 단일 테이프 탈출 시 정면 `> 2.0 m` 조건 추가
- **카메라 차선 추종 (`camera/lane_follower_core.py`)**:
  - 시계방향 어두운 직진 구간 저속화 수정 (`r=1.5m ok_both` & 직진 조향 시 직진 속도 유지)
- **기본 설정 (`lidar/lidar_drive.yaml`) 및 사이트 프리셋 (`1211_0026_히스테리시스_완성본`)**:
  - `max_speed=4.0`, `min_speed=1.0`, `max_accel=0.4`, `pp_lookahead_max=1.7`, `max_steer_rate_deg=150.0`, `front_slowdown_distance=1.2`, `front_block_dist=1.3`, `half_width=0.24`, `gap_threshold=1.5`, `side_slow_dist=0.18`, `gap_hyst_bonus=0.22`
