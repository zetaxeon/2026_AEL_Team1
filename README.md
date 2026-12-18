# 2026 자동차공학실험 — One Lab (1조)

F1TENTH 차량으로 **구간 1은 카메라로 노란 테이프 차선을 따라가고**, **구간 2는 LiDAR로 덕트(통로) 안의 벽과 장애물 사이 틈을 따라가는** 자율주행 프로젝트입니다.
두 주행기가 각자 명령을 내고, 구간 전환기(mode_manager)가 지금 구간에 맞는 쪽 명령을 골라 차량으로 보냅니다.

| 항목 | 내용 |
|---|---|
| 팀 이름 | **One Lab (1조)** |
| 팀원 | 김병오, 김남렬, 이정우, 정성재 |
| 최종 발표자료 | [2026_자동차공학실험-One_Lab.pptx](2026_자동차공학실험-One_Lab.pptx) · [2026_자동차공학실험-One_Lab.pdf](2026_자동차공학실험-One_Lab.pdf) |
| 플랫폼 | F1TENTH 차량 (Jetson), ROS 2 Humble, YDLiDAR TEA, FLIR Blackfly S 카메라, VESC |

---

## 1. 최종 구현 코드

**최종 구현 코드(실차 최종 주행본)는 [`02_히스테리시스_최종코드/`](02_히스테리시스_최종코드/) 입니다.**

| 경로 | 내용 |
|---|---|
| [`02_히스테리시스_최종코드/1205_통합주행/`](02_히스테리시스_최종코드/1205_통합주행/) | 카메라 주행기·구간 전환기·실행 세트 (`run_integrated.sh`, `integrated_launch.py`, `stop_integrated.sh`) |
| [`02_히스테리시스_최종코드/ros2_ws_src/gap_follow/`](02_히스테리시스_최종코드/ros2_ws_src/gap_follow/) | 최종 LiDAR 주행 ROS 2 패키지 (틈 선택 히스테리시스 포함) |
| [`02_히스테리시스_최종코드/tuning_site/`](02_히스테리시스_최종코드/tuning_site/) | 실차 파라미터 튜닝용 웹 사이트와 프리셋 (`profiles/ros/`) |

> 폴더 이름의 `1205`는 이 실행 세트를 처음 만든 날짜(12/5)입니다. 내용은 12/17 최종 커밋(`1217_1453_최종`)까지 반영돼 있습니다.

### 나머지 폴더 (이전 버전·개발 기록)

| 폴더 | 내용 |
|---|---|
| [`01_무적코드_히스테리시스OFF/`](01_무적코드_히스테리시스OFF/) | 12/11 버전. 최종본과 구성은 같지만 틈 선택 히스테리시스가 꺼져 있음 (`gap_hyst_bonus: 0.0`) |
| [`1204_2305_개야무짐/`](1204_2305_개야무짐/) | 12/4 실차에서 잘 달린 LiDAR 주행 코드·설정 원본 백업 |
| [`1205_1710_카메라통합용_original/`](1205_1710_카메라통합용_original/) | 12/5 카메라 통합용 LiDAR 주행본. **최종본 실행 때 하드웨어 launch(조이스틱·mux·VESC·LiDAR 드라이버)와 데드맨 게이트를 여기서 가져다 씀** (4장 참고) |
| [`1205_1710_카메라통합용_unified/`](1205_1710_카메라통합용_unified/) | 12/5 다른 LiDAR 제어기(UnifiedController) 기반의 비교용 주행본 |
| [`archive_시행착오/`](archive_시행착오/) | 실차에서 채택하지 않은 시도 (`기존_통합`, `최신_수정본`) |
| [`gap_follow/`](gap_follow/), [`team1_bringup/`](team1_bringup/), [`sim_tools/`](sim_tools/) (루트) | LiDAR 주행기 개발 코드(7단계 개선 gap follow, 통합 launch, 시뮬레이션 평가). 최종본 `02_히스테리시스_최종코드/ros2_ws_src/gap_follow`의 기반 |
| [`lane_follow/`](lane_follow/), [`wall_follow/`](wall_follow/), [`mode_manager/`](mode_manager/) (루트) | 초기(11월) 팀 패키지 구조 |
| [`docs/`](docs/) | 회차별 작업 기록 (`session_log.md`), 시뮬레이션 분석 문서 |

개발 과정의 브랜치(`lidar/*`, `camera/*`)는 작업 기록으로 그대로 보존합니다.

---

## 2. 최종 발표자료

| 형식 | 파일 |
|---|---|
| PPTX | [2026_자동차공학실험-One_Lab.pptx](2026_자동차공학실험-One_Lab.pptx) |
| PDF | [2026_자동차공학실험-One_Lab.pdf](2026_자동차공학실험-One_Lab.pdf) |

---

## 3. 프로젝트 및 구현 알고리즘 소개

트랙은 노란 테이프로 표시된 차선 구간(구간 1)과, 벽으로 둘러싸인 덕트 통로 안에 장애물(상자)이 놓인 구간(구간 2)으로 이뤄집니다.
구간 1은 카메라 차선 추종, 구간 2는 LiDAR Gap Follow로 달리고, 구간 전환기가 LiDAR 벽 거리와 카메라 상태를 보고 둘 중 하나의 명령을 고릅니다.

### 3-1. 전체 토픽 흐름

```
/flir_camera/image_raw ─→ camera_lane_follower ──── /drive_vision ─┐
                                └→ /camera_lane/status ─────────────┤
/scan ─→ gap_follow (/corner_trial/gap_follow) ─── /drive_lidar ───┼→ mode_manager ─→ /drive_auto
/scan ──────────────────────────────────────────────────────────────┘       └→ /mode, /mode_score

/drive_auto ─→ deadman_gate (RB 를 누르고 있을 때만 통과) ─→ /drive ─┐
/joy ─→ manual_drive_guard (LB 를 누르고 있을 때 수동 조종) ─→ /teleop ─┼→ ackermann_mux ─→ ackermann_to_vesc ─→ VESC
                                                                       (/teleop 우선순위 100 > /drive 10)
```

### 3-2. 카메라 차선 추종 (구간 1)

코드: [`camera/lane_auto.py`](02_히스테리시스_최종코드/1205_통합주행/camera/lane_auto.py) (차선 검출), [`camera/lane_follower_core.py`](02_히스테리시스_최종코드/1205_통합주행/camera/lane_follower_core.py) (조향·속도), [`camera/camera_lane_follower.py`](02_히스테리시스_최종코드/1205_통합주행/camera/camera_lane_follower.py) (ROS 노드)

1. **영상 → 바닥 좌표**: 영상을 640×400으로 줄이고 왜곡을 보정한 뒤(`ost.yaml`), 바닥에서 측정한 호모그래피(`H_i2g_candidate_640.npy`)로 뒷축 기준 바닥 격자(1 cm, 앞 0.4~3.0 m, 좌우 ±1.6 m)에 투영합니다.
2. **노란 테이프 검출**: HSV 범위 `(18,50,120)~(36,255,255)`로 마스크를 만든 뒤, 테이프답지 않은 조각을 버립니다. 두께가 0.21 m를 넘는 조각(햇빛 든 바닥)과 채도 중간값이 60 미만인 조각(베이지 바닥)이 대상입니다.
   - 어두운 바닥에서 아무것도 못 찾으면 밝기 기준을 60으로 낮춰 한 번 더 찾습니다 (`dark_v_min`).
3. **좌우 테이프 구분**: 가까운 조각부터 이어지는 쪽에 붙여 왼쪽/오른쪽 테이프를 나눕니다. 한쪽 테이프만 보일 때는 직전 프레임의 좌우를 0.5 s 동안 유지합니다.
4. **목표점**: 뒷축을 중심으로 한 반지름 1.25 / 1.5 / 2.0 m 원 위에서 차선 중앙점을 찾습니다.
   - 양쪽 테이프가 보이면 두 테이프에서 거리가 같은 점을 씁니다. 이때 폭이 1.00~1.25 m이고 좌우 기준 중앙이 0.08 m 안에서 일치해야 합니다.
   - 한쪽만 보이면 그 테이프에서 0.55 m 안쪽 점을 씁니다.
   - 원을 고르는 순서는 상황에 따라 다릅니다. 직선(직전 조향과 2.0 m 목표가 0.08 rad 미만)이면 2.0 m부터, 코너(직전 조향 > `corner_steer` 0.08 rad)면 1.25 m부터 봅니다.
5. **튐 방지**: 직전 목표에서 `max_jump_m`(0.40 m) + 3 m/s × 경과시간 이상 튄 목표는 버리고, 받아들인 목표는 직전 목표와 섞어 부드럽게 합니다 (직선에서는 섞는 비율 0.30).
   - 끊겼다가 한쪽 테이프로만 다시 잡을 때 크게 튄 목표는, 같은 쪽 관측이 연달아 일치해야 받아들입니다.
6. **조향·속도**:
   - 조향은 pure pursuit(휠베이스 0.335 m, 최대 0.34 rad)로 계산합니다.
   - 속도는 현재 조향과 2.0 m 목표의 조향 중 큰 값으로 정합니다. 0.05~0.18 rad 사이에서 직선 2.20 m/s → 커브 1.10 m/s로 선형으로 줄어듭니다.
   - 2.0 m 목표가 안 보이면 코너가 다가오는 것으로 보고 감속합니다.
   - 감속은 4.0 m/s², 가속은 0.4 m/s²로 제한합니다.
7. **상태 출력**: `/camera_lane/status`에 `ok_both` / `ok_left` / `ok_right` / `lost` / `no_image`를 내보냅니다. 구간 전환기가 이 값을 씁니다.

### 3-3. LiDAR Gap Follow 개선판 (구간 2)

코드: [`ros2_ws_src/gap_follow/gap_follow/core.py`](02_히스테리시스_최종코드/ros2_ws_src/gap_follow/gap_follow/core.py) (ROS 없는 순수 함수), [`gap_follow_node.py`](02_히스테리시스_최종코드/ros2_ws_src/gap_follow/gap_follow/gap_follow_node.py) (노드)
수업의 Follow the Gap 흐름(버블 → 최대 gap → 가장 먼 점)을 기준선(`algorithm: baseline`)으로 두고, 최종 주행에는 아래 7단계 개선판(`algorithm: improved`)을 썼습니다.
각도는 항상 `angle_min`·`angle_increment`·`len(ranges)`로 계산하므로 실차(YDLiDAR TEA 360°)와 시뮬레이터(270°)에서 같은 코드가 돕니다.

| 단계 | 함수 | 내용 (최종 설정값은 `lidar/lidar_drive.yaml`) |
|---|---|---|
| 1 값 정리 | `sanitize` | 0 또는 0.15 m 미만 → NaN(모름), inf·5 m 이상 → 5 m(빈 공간) |
| 2 짧은 구멍 보간 | `interp_short_gaps` | 연속 NaN 5점 이하만 선형 보간 |
| 3 중간값 필터 | `nan_median_filter` | NaN을 무시하는 5점 중간값 |
| 4 ROI | `roi_slices` | 안전 검사 ±120°, 틈 선택 ±90° (±135° 밖 = 차 뒤쪽은 사용 안 함) |
| 5 모서리 확장 | `find_breakpoints`, `find_hole_edges`, `extend_corner_pairs` | 적응형 끊김점(λ 10°, σ 0.03 m)으로 모서리를 찾고, NaN 구멍(30점 이하) 양끝 차이가 큰 곳도 모서리로 봄(`hole_mode: bridge`). 모서리마다 가까운 쪽 거리로 반폭 0.16 m만큼 먼 쪽을 덮음 |
| 6 틈 선택 | `gap_threshold_value`, `front_block`, `find_gaps`, `select_gap`, `choose_target` | 틈 기준 거리 = max(0.8 m, 보이는 최대 거리 × 0.7) (`relative`). 정면 벽이 1.3 m 안이고 진행 방향에 거의 수직이면 정면 벽 점을 틈에서 뺌. 실제 폭 ≥ 0.12 m 인 틈 중 점수가 가장 큰 틈의 **가운데**를 목표로 하고, pure pursuit(목표 거리 0.5~1.7 m, LiDAR가 뒷축 앞 0.29 m)로 조향 |
| 7 조향·속도 | `limit_steer_rate`, `speed_control` (+ 노드) | 조향 변화 200°/s 제한. 속도 = min(조향 기준, 정면 거리 기준(0.7~1.7 m), 차 옆면 거리 기준(0.15 m)), 1.0~3.0 m/s. 가속은 `max_accel` 1.0 m/s²로 제한(`/odom` 속도 + 0.15 기준, 출발 시 0.6 m/s까지는 바로 허용). 틈이 없으면 정면 < 0.35 m일 때만 정지 |

**틈 선택 히스테리시스 (`select_gap`)**: 장애물 때문에 쓸 수 있는 틈이 두 개 이상이면, 직전 목표 각도에서 0.70 rad(약 40°) 안에 있는 가장 가까운 틈의 점수(실제 폭)에 `(1 + gap_hyst_bonus)`를 곱합니다(최종 `gap_hyst_bonus: 0.25`).
비슷한 폭의 두 틈 사이에서 장애물 앞에서 좌우로 왔다 갔다 하는 것을 막습니다.

### 3-4. 구간 전환 규칙

코드: [`switch/switch_logic.py`](02_히스테리시스_최종코드/1205_통합주행/switch/switch_logic.py) (`ScoreSwitcher`), [`switch/mode_manager_node.py`](02_히스테리시스_최종코드/1205_통합주행/switch/mode_manager_node.py), 설정 [`switch/mode_switch.yaml`](02_히스테리시스_최종코드/1205_통합주행/switch/mode_switch.yaml) (`use_score_switch: true`)

스캔마다 LiDAR 섹터 최소 거리를 계산합니다: 좌 90°·우 −90° (±10°), 대각선 좌 45°·우 −45° (±22°), 정면 (±15°). 이 값과 카메라 상태로 카메라(VISION)·LiDAR(LIDAR) 점수를 0~100으로 매깁니다.

- **VISION → LIDAR (덕트 진입)**: 좌우 옆벽이 모두 1.3 m 안이면서 카메라 점수가 낮거나(≤ 10) 양쪽 벽이 1.15 m 안이면 바로 전환합니다. 한쪽이 트인 바닥에서는 LiDAR 점수를 0으로 두어 넘기지 않습니다.
- **덕트 입구 깔때기**: 카메라가 테이프를 놓쳤거나 대각선 좌우가 모두 1.0 m 안인데 아직 LIDAR로 넘어가지 않았다고 합시다. LiDAR 명령이 살아 있고(0.5 s 안, 속도 > 0) LiDAR 점수가 0보다 크면 그것을 쓰고, 아니면 조향 0°·1.15 m/s 직진으로 밀어 넣습니다(대각선 한쪽이라도 1.3 m 안일 때). 트인 바닥이면 정지합니다.
- **LIDAR → VISION (덕트 출구)**: 카메라 주행 명령이 살아 있고, 아래 중 하나면 바로 전환합니다.
  - 양쪽 테이프(`ok_both`)를 0.10 s 이상 봄 (정면 > 0.6 m, 대각선 양쪽이 모두 2.0 m 안인 상태가 아님)
  - 한쪽 테이프를 0.15 s 이상 봄 + 대각선이 열림(좌 > 3.5 m 또는 우 > 3.1 m) + 정면 > 2.0 m
  - 대각선 양쪽이 2.5 m 넘게 열림 + 카메라 `ok`
- **출구에서 카메라가 아직 못 잡았을 때**: LIDAR 모드에서 대각선 양쪽이 2.5 m 넘게 열리면 조향 0°로 직진합니다(최대 1.3 m/s). 카메라로 넘긴 직후 0.5 s는 1.3 m/s로 제한합니다.
- **채터링 방지**: 위 즉시 전환 외에는 상대 점수가 10점 이상 높은 상태가 0.2 s 이어져야 전환합니다. 전환 뒤 1.0 s는 되돌아가지 않습니다.
- **수동 전환**(디버깅): `/mode_override`에 `VISION` 또는 `LIDAR`

### 3-5. 안전장치

| 장치 | 동작 | 위치 |
|---|---|---|
| RB 데드맨 | 조이스틱 RB(버튼 5)를 누르고 있고 `/joy`·자율 명령이 각각 0.3 s 안에 왔을 때만 `/drive_auto` → `/drive` 통과. 아니면 속도 0·조향 0. 속도는 `max_speed` 4.0 m/s로 자르고 NaN·inf면 정지 | `1205_1710_카메라통합용_original/trial_deadman_gate.py`, 설정 `common/deadman.yaml` |
| LB 수동 우선 | LB(버튼 4)를 누르면 `/teleop`(우선순위 100)이 자율 `/drive`(10)보다 우선. 수동은 전진 10 km/h·후진 1.0 m/s·조향 ±20°로 제한 | `1205_1710_카메라통합용_original/manual_drive_guard.py`, `team1_bringup/config/lidar_auto_mux.yaml` |
| 명령 끊김 정지 | 전환기: 선택된 쪽 명령이 0.5 s 끊기면 정지 명령(VISION 중 덕트 입구 조건이면 3-4의 LiDAR 명령·직진으로 대체). 카메라: 영상 0.3 s 또는 유효 목표 0.5 s 없으면 정지 명령. mux 입력 timeout 0.2 s | `switch/mode_switch.yaml` `cmd_timeout`, `camera/camera_drive.yaml` |
| 중복 실행 방지 | `run_integrated.sh`가 lock 파일과 `pgrep`으로 다른 주행 launch가 떠 있으면 거부하고, 하드웨어 사용 여부를 먼저 검사 | `run_integrated.sh`, `check_hardware_idle.py` |

---

## 4. 코드 실행 방법 (Jetson)

젯슨에서 실제로 쓴 구조를 기준으로 합니다.
`run_integrated.sh`와 `integrated_launch.py`는 바로 옆 폴더 `../1205_1710_카메라통합용_original`의 하드웨어 launch, 데드맨 게이트, LiDAR 드라이버 설정, 그리고 그 폴더의 `install/`(gap_follow 빌드 결과)을 씁니다.
그래서 두 폴더를 **같은 상위 폴더 아래에 나란히** 둬야 합니다.

### 사전 조건

- `/opt/ros/humble` (ROS 2 Humble) + `spinnaker_camera_driver`
- `~/f1tenth_ws/install` (VESC·ackermann_mux·joy 등 F1TENTH 차량 스택)
- `~/team1_ws/install` (`ydlidar_ros2_driver` 등 팀 작업공간)

### 배치와 빌드

```bash
git clone https://github.com/zetaxeon/2026_AEL_Team1.git ~/2026_AEL_Team1
mkdir -p ~/team1_integration_1205
cp -r ~/2026_AEL_Team1/02_히스테리시스_최종코드/1205_통합주행 ~/team1_integration_1205/
cp -r ~/2026_AEL_Team1/1205_1710_카메라통합용_original ~/team1_integration_1205/
rm -rf ~/team1_integration_1205/1205_1710_카메라통합용_original/src/gap_follow
cp -r ~/2026_AEL_Team1/02_히스테리시스_최종코드/ros2_ws_src/gap_follow ~/team1_integration_1205/1205_1710_카메라통합용_original/src/
rm -f ~/team1_integration_1205/1205_1710_카메라통합용_original/COLCON_IGNORE
bash ~/team1_integration_1205/1205_1710_카메라통합용_original/build_trial.sh
source /opt/ros/humble/setup.bash
source ~/team1_integration_1205/1205_1710_카메라통합용_original/install/local_setup.bash
grep -c gap_hyst "$(python3 -c 'import gap_follow.core as c; print(c.__file__)')"
```

- `src/gap_follow`를 최종 패키지로 바꾸는 단계는 꼭 해야 합니다. 원본 폴더의 `gap_follow`는 히스테리시스·가속 제한이 없는 이전 코드입니다. 그대로 빌드하면 `lidar_drive.yaml`의 `gap_hyst_bonus`, `max_accel`이 오류 없이 무시된 채로 주행합니다.
- `COLCON_IGNORE`는 레포 전체를 빌드할 때 같은 이름 패키지가 중복되지 않게 넣어 둔 파일입니다. 남아 있으면 colcon이 그 폴더에서 패키지를 하나도 찾지 못합니다. **복사본에서만** 지웁니다.
- 마지막 세 줄은 빌드된 install 환경에서 실제로 import되는 `gap_follow/core.py`에 히스테리시스 코드(`gap_hyst`)가 있는지 셉니다. 0이 아니면 최종 패키지입니다.
  `--symlink-install` 빌드라 `install/` 아래에는 `core.py` 사본이 없고 `src/`를 가리키는 링크만 있어서, 이렇게 import 경로로 확인합니다.

### 실행·정지

```bash
cd ~/team1_integration_1205/1205_통합주행
bash run_integrated.sh
```

| 명령 | 동작 |
|---|---|
| `bash run_integrated.sh` | 카메라로 출발 → 덕트에서 LiDAR → 출구에서 다시 카메라 (`mode:=auto`, 기본) |
| `bash run_integrated.sh mode:=vision` | 카메라 주행기만 (전환 안 함) |
| `bash run_integrated.sh mode:=lidar` | LiDAR 주행기만 (전환 안 함) |
| `bash run_integrated.sh record:=false` | bag 기록 끔 (기본은 `bags/`에 기록) |
| `bash stop_integrated.sh` | 모터 0 확인. 그다음 launch 터미널에서 Ctrl+C |

- 자율주행은 **RB를 누르고 있는 동안만** 움직이고, LB를 누르면 사람 조종이 우선합니다.
- 다른 터미널에서 확인할 때는 같은 환경으로 맞춥니다: `export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1` 다음에 `ros2 topic echo /mode`, `ros2 topic echo /mode_score`

### 주의: 사용자 이름이 `hyu`가 아닐 때

아래 두 값은 `/home/hyu/team1_integration_1205/...` 절대경로입니다. 다른 사용자나 다른 경로에서 실행하면 실제 경로로 바꿔야 합니다.

| 파일 | 키 | 바꿀 값 |
|---|---|---|
| `1205_통합주행/camera/camera_driver.yaml` | `parameter_file` | `<배치 경로>/1205_통합주행/camera/blackfly_s_ae_roi.yaml` (자동 노출 ROI 정의) |
| `1205_통합주행/camera/camera_drive.yaml` | `debug_lost_dir` | 쓰기 가능한 폴더, 또는 `""`(끔) |

---

## 5. 파라미터 파일

모두 `02_히스테리시스_최종코드/1205_통합주행/` 기준입니다.

| 바꾸고 싶은 것 | 파일 |
|---|---|
| 카메라 주행 속도·조향·코너 판정 | `camera/camera_drive.yaml` |
| 카메라 드라이버 (프레임, 노출, 자동 노출 ROI = 화면 아래 42 %) | `camera/camera_driver.yaml`, `camera/blackfly_s_ae_roi.yaml` |
| 카메라 보정값 | `camera/ost.yaml`, `camera/H_i2g_candidate_640.npy` |
| LiDAR 주행 파라미터 (7단계, 히스테리시스) | `lidar/lidar_drive.yaml` |
| 구간 전환 조건 | `switch/mode_switch.yaml` |
| 데드맨 버튼·자율주행 최종 속도 상한 | `common/deadman.yaml` |
| 조이스틱·VESC·mux·LiDAR 드라이버 | `../1205_1710_카메라통합용_original/team1_bringup/config/` |
| 튜닝 사이트 프리셋 | `02_히스테리시스_최종코드/tuning_site/profiles/ros/` |

---

## 6. 테스트 (ROS 없이)

LiDAR 계산부와 구간 전환 로직은 ROS 없이 pytest로 확인할 수 있습니다 (numpy, pytest 필요).

```bash
cd 02_히스테리시스_최종코드
python3 -m pytest ros2_ws_src/gap_follow 1205_통합주행/switch -q
```

`ros2_ws_src/gap_follow/test/test_core.py`(84개), `1205_통합주행/switch/test_score_switch.py`(23개), `test_switch_lost.py`(15개)가 실행됩니다.
