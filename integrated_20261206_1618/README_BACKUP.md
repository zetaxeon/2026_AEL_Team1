# 2026-12-06 16:18 통합주행 검증 완료 백업 스냅샷

- **백업 시점**: 2026-12-06 16:18 KST
- **주요 반영 및 검증 내용 (오후 14랩 / 51회 전환 로스백 검증 완료)**:
  1. `switch_logic.py`: 단일 테이프 `LIDAR → VISION` 탈출에 `front > 2.0 m` 조건 추가 (덕트 내 오전환 0건, `ok_both` 조기 전환 유지)
  2. `switch_logic.py`: `left_near / right_near` `< 1.6 m` 도입 + CCW 입구 즉시 전환 (비전 1초 튐 0건, CCW 덕트 입구 여유거리 0.15~0.20 m → 평균 0.31 m)
  3. `lane_follower_core.py`: `r = 2.0 m` 미검출 시 `r = 1.5 m` `ok_both` + `|steer| < 0.06` 직선 속도 유지 (CW 어두운 직선 급감속 0건, VISION 6.4 s → 5.5 s)
  4. `gap_follow` 튜닝: `max_steer_rate_deg = 130.0°/s` (CCW 출구 최대 조향속도 214 → 146°/s)
