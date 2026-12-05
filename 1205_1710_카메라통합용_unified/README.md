# 1205_1710 카메라 통합용 LiDAR 주행기 (`unified` — 1204 통합본 v1 + `1205_1710` 프리셋)

12/5 실차 테스트에서 **가장 부드러운 조향(급반전 -79%)과 최고속도(`2.03 m/s`)**를 기록한 **`unified` (`1204 통합본 v1`)**에 `1205_1710_속도빠름_가운데장애물통과` 프리셋을 반영한 통합 기준본입니다.

- **기반 코드**: 젯슨 `unified` (`UnifiedController` = Gap Follow V2 안정화 + 31cm 미만 좁은 대체 후보 + 틈 소실 시 직전 방향 유지)
- **적용 프리셋**: `1205_1710_속도빠름_가운데장애물통과` (`corner_drive.yaml`, `corner_deadman.yaml` 반영 완료)
- **12/5 실차 검증**: 총 16회 자율주행 중 **11회 무접촉 완주 (68.8%)**, 0.6초 급반전 `0.47회/10초` (`original` 대비 -79%), 초당 조향변화 `18.5°/s` (-30%)

---

## 1. 카메라 통합 시 핵심 인터페이스
- **ROS 2 노드**: `/corner_trial/gap_follow` (`src/gap_follow/gap_follow/gap_follow_node.py` + `unified_controller.py` + `gap_stability.py` + `core.py`)
- **입력 / 출력**: `/scan` (`LaserScan`) → `/drive_auto` (`AckermannDriveStamped`) → `trial_deadman_gate.py` (`max_speed: 4.0`) → `/drive` → `ackermann_mux` → VESC
- **ROS 환경**: `ROS_DOMAIN_ID=93`, `ROS_LOCALHOST_ONLY=1`

---

## 2. 적용된 핵심 파라미터 (`1205_1710_속도빠름_가운데장애물통과`)
- `gate_max_speed` (`corner_deadman.yaml`): **`4.0 m/s`**
- `max_steer_rate_deg`: **`180.0 °/s`**
- `half_width`: **`0.20 m`**
- `gap_threshold`: **`1.7 m`**
- `use_gap_stability: true`, `gap_target_tau_s: 0.25` *(고속 코너 탈출 시 안쪽 벽 끌림이 보이면 `0.10 ~ 0.14`로 낮추면 개선)*
- `use_widest_gap_fallback: true`, `hold_gap_direction: true`
