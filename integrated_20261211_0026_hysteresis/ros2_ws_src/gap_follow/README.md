# gap_follow (구간2 · LiDAR 덕트 통로 + 장애물 회피)

- 계산: `gap_follow/core.py` (ROS 없는 순수 함수) — `python3 -m pytest gap_follow -q`
- 노드: `gap_follow_node` — `/scan` → `/drive`. `team1_launch.py` 에서 `/drive_lidar` 로 리매핑
- 파라미터: `team1_bringup/config/params.yaml` 의 `gap_follow` 섹션 (= `gap_safe.yaml`), 랩타임용 `gap_fast.yaml`.
  실행 중 `ros2 param set /gap_follow <이름> <값>` 또는 rqt_reconfigure
- `debug: true` 면 `/gap/scan_pre`, `/gap/scan_ext`, `/gap/breakpoints`, `/gap/target` 발행 → `sim_gap_debug_launch.py`

| `algorithm` | 내용 |
|---|---|
| `baseline` | 수업(ailab `reactive_node.py`) 원본. 아래 토글 무시 |
| `improved` | 1~7단계 (설계 표: [`docs/gap_follow_sim.md`](../docs/gap_follow_sim.md) 6장) |

| 토글 (improved) | 단계 |
|---|---|
| `use_preprocess` | 1~4: 값 정리(0→NaN, inf→max_range), 짧은 구멍 보간, NaN 무시 중간값, ROI safety/select |
| `use_disparity` | 5: 끊김점(`disparity_mode` fixed / adaptive) + `half_width` 확장 |
| `use_pp_steer` | 6: 목표점 → pure pursuit 조향 |
| `use_steer_rate_limit` | 7: 조향 변화율 `max_steer_rate_deg` 제한 |
| `use_speed_control` | 7: 조향·정면·측면 거리 연속 감속 (`min_speed`~`max_speed`) |

`max_speed` 는 모든 설정에서 최종 상한 (실차 첫 주행 1.0 이하). 콜백 처리시간은 `timing_log_period` 마다 로그.
