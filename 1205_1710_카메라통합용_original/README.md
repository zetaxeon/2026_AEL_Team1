# 1205_1710 카메라 통합용 LiDAR 주행기 (`original` + `1205_1710_속도빠름_가운데장애물통과`)

카메라 주행 모듈과의 최종 통합을 위해 정리한 **실차 검증 완료 LiDAR Gap Follow 기준본**입니다.

- **기반 코드**: `1204_2305_개야무짐` (`original` — 안정화/후진 미포함, 12/4·12/5 실차 테스트 최다 완주 기준선)
- **적용 프리셋**: `1205_1710_속도빠름_가운데장애물통과` (`corner_drive.yaml`, `corner_deadman.yaml`에 바로 반영 완료)
- **브랜치**: `lidar/Seongjae` (루트 colcon 빌드 충돌 방지를 위해 `COLCON_IGNORE` 유지)

---

## 1. 카메라 통합 시 핵심 인터페이스

| 항목 | 값 |
| :--- | :--- |
| **ROS 2 노드** | `/corner_trial/gap_follow` (`gap_follow/gap_follow_node.py`) |
| **입력 토픽** | `/scan` (`sensor_msgs/msg/LaserScan`) |
| **출력 토픽** | `/drive_auto` (`ackermann_msgs/msg/AckermannDriveStamped`) |
| **안전 게이트 / Mux** | `/drive_auto` → `trial_deadman_gate.py` (RB, `max_speed: 4.0`) → `/drive` → `ackermann_mux` → VESC |
| **수동 우선** | LB (`manual_launch.py` / `lidar_auto_mux.yaml`) |
| **코너 공통 한계속도** | `1.5 m/s` (`manual_10kph_vesc.yaml`, `manual_drive_guard.py`) |
| **ROS 환경** | `ROS_DOMAIN_ID=93`, `ROS_LOCALHOST_ONLY=1` |

> **카메라 팀원 참고**: 카메라 주행 노드와 전환(`mode_manager` / `ackermann_mux`) 통합 시, 이 패키지의 `src/gap_follow` 노드와 `team1_bringup/config/corner_drive.yaml` 파라미터를 그대로 연결해 `/drive_auto`(또는 mux의 LiDAR 입력 토픽)로 라우팅하면 됩니다.

---

## 2. 적용된 프리셋 값 (`1205_1710_속도빠름_가운데장애물통과`)

기존 `1204_2305_개야무짐` 대비 변경된 4개 항목을 굵게 표시했습니다:

| 파라미터 | 파일 | 값 | 비고 |
| :--- | :--- | :---: | :--- |
| **`gate_max_speed`** | `corner_deadman.yaml` (`max_speed`) | **`4.0 m/s`** | 기존 `3.5 → 4.0` |
| **`max_steer_rate_deg`** | `corner_drive.yaml` | **`180.0 °/s`** | 기존 `110 → 180` (급전환 응답 개선) |
| **`half_width`** | `corner_drive.yaml` | **`0.20 m`** | 기존 `0.19 → 0.20` |
| **`gap_threshold`** | `corner_drive.yaml` | **`1.7 m`** | 기존 `1.6 → 1.7` (가운데 장애물 통과 안정화) |
| `max_speed` / `min_speed` | `corner_drive.yaml` | `4.0 / 1.0 m/s` | 동일 |
| `pp_lookahead_max` | `corner_drive.yaml` | `1.3 m` | 동일 |
| `max_steering_angle_deg` | `corner_drive.yaml` | `20.0 °` | 동일 |
| `front_block_dist` | `corner_drive.yaml` | `2.0 m` | 동일 |
| `front_slowdown_distance` | `corner_drive.yaml` | `1.2 m` | 동일 |
| `side_slow_dist` | `corner_drive.yaml` | `0.25 m` | 동일 |
| `max_fill_gap` / `max_bridge` | `corner_drive.yaml` | `5 / 30` | 동일 |

---

## 3. 주요 파일 경로
- 알고리즘 핵심: `src/gap_follow/gap_follow/core.py`, `src/gap_follow/gap_follow/gap_follow_node.py`
- 주행 파라미터: `team1_bringup/config/corner_drive.yaml`
- 데드맨/속도 상한: `team1_bringup/config/corner_deadman.yaml`
- Mux 설정: `team1_bringup/config/lidar_auto_mux.yaml`
- 단독 실행: `bash build_trial.sh` → `bash run_lidar_auto.sh`
- 원본 프리셋 파일: `profiles/ros/1205_1710_속도빠름_가운데장애물통과.json`, `.yaml`
