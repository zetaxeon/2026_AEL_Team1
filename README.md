# 2026_AEL_Team1

2026 자동차공학실험 1조 — F1TENTH(Roboracer) 카메라 차선 추종 + LiDAR 파이프 벽 주행/장애물 회피

## 주행 코드 선택

이 브랜치의 주행본을 아래 네 폴더로 구분한다. 각 폴더의 소스와 설정을 함께 사용한다.

| 주행본 | 역할 | 검증 상태 |
|---|---|---|
| [기존 통합](기존_통합/README.md) | 카메라·LiDAR·구간 전환 및 18° 코너 진입 개발 코드 | 코너 제어는 시뮬레이션/합성 스캔 검증 |
| [1204_2305_개야무짐](1204_2305_개야무짐/README.md) | 잘 달리던 20° LiDAR 주행 코드·설정 원본 | 당시 실차 주행본 보존 |
| [최신 수정본](최신_수정본/README.md) | 틈 유지·작은 반전 억제·직진 기억 해제·웹 고급 조정 | 로컬 테스트/bag 재계산, 최신 상태 실차 미검증 |
| [1205 2단계 경로 예측](1205_2단계_경로예측/README.md) | 선정된2단계 원호 계획기와 독립 실차 입출력 어댑터 | 계획기 합성64조건61통과, 새 ROS 어댑터 실차 미검증·기본1m/s |

기존 통합과 실제 잘 달렸던 주행본은 서로 다른 코드다. 최신 수정본은 `1204_2305_개야무짐`을 바탕으로 한다.
폴더별 빌드·실행 방법은 각 README에 있다. 기준 주행본은 변경하지 않았다.
루트 패키지들은 기존 작업공간의 빌드 경로 호환을 위해 유지한다. 버전 폴더의 `COLCON_IGNORE`는
전체 저장소를 빌드할 때 같은 이름의 패키지가 중복 탐색되는 것을 막는다.

## 구조

| 폴더 | 내용 | 토픽 |
|---|---|---|
| `lane_follow/` | 구간1: 노란 테이프 차선 추종 (IRCV) | `/flir_camera/image_raw` → `/drive_vision` |
| `gap_follow/`, `wall_follow/` | 구간2: 수업 코드 복사 후 개선 (AILAB) | `/scan` → `/drive_lidar` (launch에서 리매핑) |
| `mode_manager/` | 구간 전환 + 정지 안전장치 | `/drive_vision`, `/drive_lidar`, `/scan` → `/drive`, `/mode` |
| `team1_bringup/` | 전체 launch, `config/params.yaml` | |
| `docs/` | 회차별 기록 (Proposal·보고서 재료) | |

```
/flir_camera/image_raw → lane_follow ─ /drive_vision ─┐
/scan → gap_follow/wall_follow ─ /drive_lidar ────────┼→ mode_manager → /drive → ackermann_mux(f1tenth_stack) → VESC
/scan ────────────────────────────────────────────────┘          └→ /mode
```

## 설치

```bash
mkdir -p ~/team1_ws/src && cd ~/team1_ws/src
git clone https://github.com/zetaxeon/2026_AEL_Team1.git
cd ~/team1_ws
source ~/f1tenth_ws/install/setup.bash   # VESC·mux·LiDAR 드라이버 (건드리지 않음)
colcon build --symlink-install --allow-overriding gap_follow
source install/setup.bash
```

`colcon build`는 항상 워크스페이스 루트(`~/team1_ws`)에서 실행.

## 실행 (터미널 3개)

```bash
# 1) 차량 스택
ros2 launch f1tenth_stack bringup_launch.py
# 2) 카메라
ros2 launch spinnaker_camera_driver driver_node.launch.py camera_type:=blackfly_s serial:="'<시리얼>'"
# 3) 팀 노드
ros2 launch team1_bringup team1_launch.py lidar_exec:=<수업 LiDAR 노드 실행파일>
```

- 자율주행 명령은 조이스틱 **RB(deadman)** 를 누르고 있을 때만 차량에 전달됨 (f1tenth_stack 기본 동작)
- 수동 구간 전환(디버깅): `ros2 topic pub --once /mode_override std_msgs/String "data: LIDAR"`
- 현재 구간 확인: `ros2 topic echo /mode`

## 규칙

- `main` = 실차에서 돌아간 코드만. 작업은 브랜치(`이름/기능`)에서 → PR 또는 팀 확인 후 merge
- 파라미터는 코드에 하드코딩 금지 → `team1_bringup/config/params.yaml`
- 주행마다 rosbag 기록, bag 파일은 레포 말고 공유 드라이브에
- 바꾼 것·이유·결과는 `docs/session_log.md`에 기록

## 테스트 (ROS 없이 로직만)

```bash
cd ~/team1_ws/src/2026_AEL_Team1
python3 -m pytest mode_manager lane_follow gap_follow
```


## 1204_2305_개야무짐 주행본

당시 주행 코드·설정·튜닝 사이트·실행 파일은 [1204_2305_개야무짐/](1204_2305_개야무짐/README.md)에 모아 두었다.
