# gap_follow (구간2 · LiDAR 덕트 통로 + 장애물 회피)

수업(ailab `reactive_node.py`) 흐름을 따라 새로 작성: 전처리 → 버블 → 최대 gap → 목표점 → 조향/속도.

- 계산: `gap_follow/core.py` (ROS 없는 순수 함수) — `python3 -m pytest gap_follow -q`
- 노드: `gap_follow_node` — `/scan` → `/drive`. `team1_launch.py` 에서 `/drive_lidar` 로 리매핑
- 파라미터: `team1_bringup/config/params.yaml` 의 `gap_follow` 섹션 (인덱스 하드코딩 없음, 각도는 angle_min/angle_increment 로 계산)
- 기능 스위치 (전부 false = 수업 방식 기준선)

| 스위치 | 내용 |
|---|---|
| `use_preprocess` | 0/inf/nan 무효(주변 유효값 중 가까운 쪽으로 채움), 15cm 안 제거, 앞 ±120°·5m ROI, 중간값 필터, 동률 목표점은 가운데 |
| `use_disparity` | 차폭/2 + 여유 만큼 disparity extender |
| `use_speed_control` | 조향각·앞쪽 거리로 연속 감속 (`min_speed`~`max_speed`) |
| `use_steer_rate_limit` | 조향 변화율 `max_steer_rate_deg` [°/s] 제한 |

`max_speed` 는 모든 설정에서 최종 상한 (실차 첫 주행 1.0 이하). 콜백 처리시간은 `timing_log_period` 마다 로그.

시뮬 평가·맵·rviz 실행법: [`docs/gap_follow_sim.md`](../docs/gap_follow_sim.md)
