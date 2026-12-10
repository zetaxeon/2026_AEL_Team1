# 2026-12-10 16:08 통합주행 백업 스냅샷 (장애물 회피 + 히스테리시스 반영)

- **기반**: `lidar/Seongjae-integrated-20261206-1618` + 12/06 16:32 젯슨 적용분 반영
- **주요 반영 내용**:
  1. `gap_follow/core.py` & `gap_follow_node.py`: 장애물로 좌우 틈 분기 시 직전 목표 각도(`prev_alpha`) 방향(±25°)에 폭 +22% 히스테리시스 보너스 추가 (좌우 고민/진동 방지)
  2. 장애물 회피 파라미터 프리셋 (`tuning_site/profiles/ros/1210_1608_장애물회피_히스테리시스.yaml`):
     - `gap_threshold: 2.0`, `half_width: 0.25`, `front_block_dist: 2.5`, `max_steer_rate_deg: 150.0` (`0019` 기반)
  3. `switch_logic.py`: 덕트 내 단일 테이프 `front > 2.0 m` + `left_near / right_near < 1.6 m` 및 CCW 입구 즉시 전환
  4. `lane_follower_core.py`: CW 어두운 직선 `r = 1.5 m` `ok_both` + `|steer| < 0.06` 직선 속도 유지
