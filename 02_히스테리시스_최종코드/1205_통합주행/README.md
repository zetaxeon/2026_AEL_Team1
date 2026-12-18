# 1205 통합주행 — 카메라 주행기 + 라이다 주행기 + 구간 전환

카메라 차선 주행으로 출발해서, 덕트에서 라이다 Gap Follow 로 넘어가는 실행 세트입니다.
라이다 쪽은 `1205_1710_카메라통합용_original` (12/5 실차 검증본) 을 **고치지 않고** 그대로 가져다 씁니다.

## 무엇을 고치려면 어디를 보나

| 바꾸고 싶은 것 | 파일 |
| :--- | :--- |
| 카메라 주행 속도·조향 | `camera/camera_drive.yaml` |
| 카메라 차선 검출·주행 코드 | `camera/lane_auto.py` (검출), `camera/lane_follower_core.py` (조향·속도), `camera/camera_lane_follower.py` (ROS 노드) |
| 라이다 주행 파라미터 | `lidar/lidar_drive.yaml` (원본 `corner_drive.yaml` 사본, 출력 토픽만 다름) |
| 라이다 주행 코드 | `../1205_1710_카메라통합용_original/src/gap_follow` → 고친 뒤 `build_trial.sh` |
| 카메라 ↔ 라이다 전환 조건 | `switch/mode_switch.yaml` (코드 `switch/mode_manager_node.py`, `switch_logic.py`) |
| 자율주행 최종 속도 상한 (RB 데드맨) | `common/deadman.yaml` |
| 조이스틱·VESC·mux·라이다 드라이버 | 원본 폴더 `team1_bringup/config/` (여기서는 안 건드림) |

카메라 쪽과 라이다 쪽은 서로의 파일을 읽지 않습니다. 한쪽 주행기를 고쳐도 다른 쪽에는 영향이 없습니다.
둘이 만나는 곳은 토픽 두 개뿐입니다: 카메라 → `/drive_vision`, 라이다 → `/drive_lidar`.

## 구조

```
/flir_camera/image_raw → camera_lane_follower ── /drive_vision ─┐
/scan → gap_follow (원본 코드) ─────────────────── /drive_lidar ─┼→ mode_manager → /drive_auto → deadman_gate(RB) → /drive → ackermann_mux(LB 우선) → VESC
/scan ───────────────────────────────────────────────────────────┘        └→ /mode (VISION | LIDAR)
```

- 전환 (12/5 실차로 맞춤): 아래 "구간 전환 규칙" 참고
- 추가 전환 (12/5): 카메라가 테이프를 0.3 초 놓쳤고(`/camera_lane/status` = lost) 좌/우 한쪽 벽이라도 1.0 m 안 → 바로 LIDAR.
  덕트 입구가 깔때기라 테이프 끝에서는 한쪽 벽만 보임 (실측 왼 5.09 / 오 0.71 m). 이때는 양쪽 벽을 한 번 볼 때까지 VISION 복귀 안 함
- 정지: RB 를 떼거나, 고른 쪽 명령이 0.3 초 끊기면 정지. 카메라는 사진·목표점이 0.3 초 없으면 스스로 정지 명령
- 환경: 원본과 같이 `ROS_DOMAIN_ID=93`, `ROS_LOCALHOST_ONLY=1` (카메라 드라이버도 이 launch 안에서 같이 뜸)

## 구간 전환 규칙 (12/5 실차 주행으로 맞춤)

| 언제 | 무엇을 | 왜 |
| :--- | :--- | :--- |
| 카메라가 테이프를 놓침 + 좌/우 한쪽 벽 1.5 m 안 | → APPROACH: 0.6 m/s, 직전 조향 ±0.1 rad, 최대 2 m | 테이프 끝은 덕트 깔때기 밖. 여기서 라이다로 넘기면 트인 바깥 바닥으로 꺾음 (충돌 2회). 방향·코너 상관없이 |
| APPROACH 중 좌우 벽 둘 다 1.0 m 안 | → LIDAR (테이프가 다시 보이면 → VISION) | 통로 안에 들어온 뒤에만 라이다 |
| 좌우 벽 둘 다 0.8 m 안 5스캔 (원래 규칙) | → LIDAR | 덕트 안에서 출발할 때 |
| 라이다 중 좌우 벽 둘 다 1.1 m 밖 3스캔 | → EXIT: 0.5 m/s 직진 (최대 2 m) | 출구에서 라이다가 트인 쪽으로 꺾어 테이프 밖으로 나감 |
| EXIT 중 카메라가 테이프(양쪽 또는 한쪽) 0.2 s | → VISION (그 뒤 1 s 안에 놓치면 다시 EXIT) | 출구 직진 0.7 m/s |
| 덕트 안 라이다 → 카메라 (옛 규칙) | 끔 (`allow_return: false`) | 덕트 안에서 노란색을 보고 잘못 넘어감 |

어두운 바닥(덕트 뒤)에서는 테이프 밝기가 낮아서, 못 찾았을 때만 낮은 밝기 기준(`dark_v_min` 60)으로 한 번 더 찾음.

## 실행 (Jetson)

```bash
# 처음 한 번 (라이다 gap_follow 빌드, 원본 폴더 install/ 에 생김)
bash ../1205_1710_카메라통합용_original/build_trial.sh

bash run_integrated.sh                 # 카메라로 출발 → 덕트에서 라이다 (기본 mode:=auto)
bash run_integrated.sh mode:=vision    # 카메라 주행기만 (전환 안 함)
bash run_integrated.sh mode:=lidar     # 라이다 주행기만 (전환 안 함)

bash stop_integrated.sh                # 모터 0 확인 → 그다음 launch 터미널 Ctrl+C
```

- RB 를 누르고 있는 동안만 자율주행, LB 는 사람 조종 우선 (원본과 같음)
- 현재 구간: `ros2 topic echo /mode` (같은 터미널 환경: `export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1`)
- 수동 전환: `ros2 topic pub --once /mode_override std_msgs/String "data: LIDAR"`
- 기록: `bags/` (카메라·전환 토픽 포함)

## 처음 맞춰 볼 것

1. `camera/camera_driver.yaml`: Jetson `~/camera_lane` 에서 쓰던 카메라 드라이버 설정을 복사해 둠
2. 카메라 속도는 1.0 / 0.7 로 시작 (12/3 검증값 1.8 / 0.9). VESC 조향 중립이 그때와 다를 수 있어서
3. 덕트 입구: 테이프 끝에서는 양쪽 벽 조건이 안 맞아서 위의 추가 전환(`lane_lost_wall_dist`)으로 넘김.
   `camera_drive.yaml` 의 `lost_crawl_m`(테이프를 놓친 뒤 직전 조향으로 천천히 더 감)은 기본 꺼짐, 예비용
4. 라이다 쪽 속도는 원본 그대로 (최소 1.0, 최대 4.0 m/s, 데드맨 상한 4.0)
