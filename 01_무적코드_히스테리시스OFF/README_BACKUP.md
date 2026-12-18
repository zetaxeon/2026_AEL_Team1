# 01. 무적코드 일반버전 (히스테리시스 OFF) — 2026-12-11

- **라이다 주행기**: 히스테리시스 OFF (`gap_hyst_bonus = 0.0`, 개야무짐 원본 로직)
- **기본 적용 프리셋 (`lidar/lidar_drive.yaml`)**: `1211_1637_무적코드`
  - `max_speed=4.0`, `min_speed=1.0`, `max_accel=0.4`, `pp_lookahead_max=1.4`, `max_steer_rate_deg=180.0`, `front_slowdown_distance=1.5`, `front_block_dist=2.0`, `half_width=0.21`, `gap_threshold=1.7`, `side_slow_dist=0.25`, `gap_hyst_bonus=0.0`
- **모드 전환기 (`switch/`)**: 12/11 최종 개선 반영 (덕트 입구 `1.15 m/s`, 출구 대각선 열림 직진 `0°` & 즉시 전환, `exit_slow_speed=1.3 m/s`, `exit_slow_s=0.5s`)
- **프리셋 폴더**: `tuning_site/profiles/ros/` (`1211_1637_무적코드`, `1211_1642_무적코드_느린버전안전빵`, `1211_1604_장애물X_개빠름마지노선찐찐막` 등 전체 포함)
