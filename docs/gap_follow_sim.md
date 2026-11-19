# Gap follow 시뮬 평가 (구간2 LiDAR)

> 작성: 2026-11-19, 브랜치 `brian/gap-follow`. 수치는 전부 시뮬(f1tenth_gym) 결과.
> 차 크기 0.58×0.31 m, 휠베이스 0.33 m 는 **f1tenth_gym 기본값 = 임시값** (실차 실측 후 수정).

## 1. 기준선 = 수업 템플릿 방식

`gap_follow/gap_follow/core.py` 는 수업 `reactive_node.py` 흐름(전처리 → 버블 → 최대 gap → 목표점 → 조향/속도)을
그대로 따르고, 기능 스위치 4개를 전부 끄면 수업 방식이 된다. 시뮬 기준선 설정 파일: `team1_bringup/config/sim_baseline.yaml`.

| 항목 | 수업 템플릿 (주석/기본값) | 팀 기준선 (`params.yaml`) | 비고 |
|---|---|---|---|
| 앞쪽 시야 | `field_of_view` 180° | `baseline_fov_deg` 180.0 | 같음 |
| 최대 거리 | `max_lidar_distance` 10.0 m | `baseline_max_range` 10.0 | 같음 |
| 이상값 | nan·-inf→0, +inf→max, clip [0, max] | 같음 | |
| 평활화 | 이동평균 5개, `np.convolve(mode='same')` | `smoothing_window` 5, same | 같음 |
| 버블 | 반경 0.45 m, 각도 `arctan2(r, d)` | `bubble_radius` 0.45 | 같음 |
| 최대 gap | 0보다 큰 연속 구간 중 최장 | `gap_min_range` 0.0 | 같음 |
| 목표점 | gap 안 최댓값 `argmax` (첫 번째) | 같음 | 동률 가운데 고르기는 `use_preprocess` 일 때만 |
| 최대 조향 | 24° | `max_steering_angle_deg` 24.0 | 같음 |
| 속도 (직선/코너/급코너) | 1.5 / 1.0 / 0.5 m/s | 1.5 / 1.0 / 0.5 | 같음 |
| 속도 기준 | 앞 < 0.7 m → 급코너, 앞 < 2.5 m 또는 \|조향\| > 20° → 급코너, > 10° → 코너 | `front_stop_distance` 0.7, `front_slowdown_distance` 2.5, `sharp_steer_deg` 20.0, `corner_steer_deg` 10.0 | 같음. 수업은 20°/10° 하드코딩 → 파라미터로 뺌. 두 번째 조건의 반환값은 템플릿 빈칸이라 주석("급코너 속도")대로 해석 |
| 앞쪽 거리 | 정면 ±5° 구간을 따로 잘라 이동평균 후 양수 중간값 | `front_half_angle_deg` 5.0, 같은 방식 | 처음엔 180° 전처리 결과를 썼다가 **수업 방식으로 맞춤** |
| 속도 상한 | 없음 | `max_speed` (항상 적용) | 실차 안전용. `params.yaml` 은 1.0, `sim_baseline.yaml` 은 1.5 로 올려 수업과 같게 |
| gap 없음 | (0,0) → 0번 빔 방향으로 조향 | 속도 0 (정지) | 안전용으로 의도적으로 다름. 시뮬에서는 발생하지 않음 |

## 2. 시뮬 트랙 맵

`python3 -I sim_tools/make_track_maps.py --preview` → `team1_bringup/maps/track_w{폭}_b{막는비율}.*`, 미리보기 `docs/figures/*_preview.png`

레이아웃은 수업 공지 `261119_미션및운영일정공지.pdf` 5쪽 트랙 그림을 따름. **치수는 미공개 → 그림 비율로 어림한 가정값.**

- 닫힌 stadium 트랙, 반시계: 아래 직선(+x) → 오른쪽 반원 → 위 직선(−x) → 왼쪽 반원
- 직선 6 m ×2, 안쪽 덕트 반원 반지름 1.5 m (≈ 통로 폭의 1.5배, 그림 비율), 중심선 반지름 = 1.5 + 폭/2. 폭 1.0 m 에서 둘레 24.57 m
- **카메라 구간(벽 없음, 둘레 1/4)**: 아래 직선 가운데 → 오른쪽 반원 중간 (폭 1.0: s 3.00~9.14). 안쪽·바깥 덕트 모두 없음 = 인필드도 열려 있음
- 덕트 두께 0.1 m, 트랙 바깥 1.5 m 에 실내 벽
- 상자 3개 (길이 0.4 m, 깊이 = 폭 × `block`): 위 직선 오른쪽 **바깥 벽**, 위 직선 왼쪽 끝 **안쪽 벽**, 왼쪽 반원 출구 **안쪽 벽**
- **기본 시험 block 0.4, 한계 시험 block 0.5**

| 맵 | 통로 폭 | block | 상자 옆 틈 | **틈 − 차폭** | 용도 |
|---|---|---|---|---|---|
| track_w1.0_b0.3 | 1.0 | 0.3 | 0.70 | +0.39 | 쉬움 |
| track_w1.0_b0.4 | 1.0 | 0.4 | 0.60 | +0.29 | **기본** |
| track_w1.0_b0.5 | 1.0 | 0.5 | 0.50 | +0.19 | 한계 |
| track_w0.8_b0.4 | 0.8 | 0.4 | 0.48 | +0.17 | 기본 (좁은 통로) |
| track_w1.2_b0.4 | 1.2 | 0.4 | 0.72 | +0.41 | 기본 (넓은 통로) |

![track](figures/track_w1.0_b0.4_preview.png)

## 3. 평가 방법

`sim_tools/eval_gap_follow.py` — ROS 없이 f1tenth_gym 을 직접 step 하며 `core.compute_drive` 호출.

**미션 평가 (공지 기준: 3바퀴, 최대 5분, 완주 점수 3바퀴 20 / 2바퀴 15 / 1바퀴 10 / 0바퀴 5)**
1. 카메라 구간 시작 + 1 m 에서 출발 (자세 랜덤화: s ±0.3 m, 횡 ±0.1×폭, yaw ±5°, seed = 회차)
2. `mode_manager/switch_logic.py` 를 그대로 사용 (파라미터 = params.yaml `mode_manager`):
   좌·우(±90° ±10°) 최소 거리가 둘 다 `wall_dist_thresh`(0.8 m) 안인 스캔 `enter_count`(5) 연속 → LIDAR,
   벽 없는 스캔 `exit_count`(10) 연속 → VISION
3. VISION + 카메라 구간 안 → 통로 중심선 pure pursuit (lane_follow 대용, lookahead·wheelbase = params.yaml `lane_follow`, 1.0 m/s)
4. LIDAR → gap follow. VISION 인데 카메라 구간 밖이면(차선 없음) gap follow 유지 + `mode_drops` 기록
5. 3바퀴 / 충돌 / 역주행 / 3초 정지 / 300 s 에서 종료. `--section-only` 면 첫 LiDAR 구간만 (튜닝용)

- 제어 20 Hz (실차 LiDAR), 물리 0.01 s. 시뮬 LiDAR 270°/1080점, 차 앞 0.275 m
- 충돌 = 차 외곽(0.58×0.31)이 맵 벽에 닿음. gym 내장 TTC 판정은 끔 (벽에서 0.18 m 떨어져도 충돌로 잡고 차를 세웠음)
- 결과 CSV `sim_tools/results/{baseline,all_on}.csv`: 바퀴 수, 완주 점수, 바퀴별 시간, 전환 위치·횟수, 전환 후 진행, `mode_drops`, 충돌 x/y/s, 전체 최소 벽 거리, 전환 구간 최소 벽 거리(`trans_min_clearance`, 전환 후 `--transition-len` 3 m), 조향 변화율, 계산시간

```bash
cd ~/sim_ws/src/2026_AEL_Team1        # venv/conda 끄고 시스템 python3
python3 sim_tools/eval_gap_follow.py -n 10 --trace --tag baseline --overrides team1_bringup/config/sim_baseline.yaml \
  --maps track_w1.0_b0.3 track_w1.0_b0.4
python3 sim_tools/eval_gap_follow.py -n 10 --trace --tag all_on --overrides team1_bringup/config/sim_all_on.yaml \
  --maps track_w1.0_b0.3 track_w1.0_b0.4
python3 -I sim_tools/plot_traces.py --map track_w1.0_b0.4 --out docs/figures/traj_mission_track_w1.0_b0.4.png \
  --trace baseline=sim_tools/results/baseline_track_w1.0_b0.4_0_trace.csv \
  --trace all_on=sim_tools/results/all_on_track_w1.0_b0.4_0_trace.csv
```
(`plot_traces.py` 만 `python3 -I`: `~/.local` matplotlib 이 numpy≥1.23 을 요구해 시스템 numpy 1.22 와 충돌. `eval` 은 `-I` 금지 — f110_gym 이 `~/.local` 에 있음)

## 4. 결과 (2026-11-19, 미션 평가, 각 10회)

- baseline = `sim_baseline.yaml` (스위치 전부 off, 최대 1.5 m/s) / all_on = `sim_all_on.yaml` (스위치 전부 on, **튜닝 전 기본값**, 최대 1.0 m/s)
- 폭 1.0 기준 카메라 구간 s 3.00~9.14, 오른쪽 반원 s 6.00~12.28, 상자 s 14.18 / 17.88 / 22.68

| 설정 | 맵 | 틈−차폭 [m] | 바퀴 평균 | 완주 점수 평균 | 전환 위치 s | 전환 후 진행 [m] | 충돌 s | mode_drops | 조향 변화율 [°/s] |
|---|---|---|---|---|---|---|---|---|---|
| baseline | track_w1.0_b0.3 | +0.39 | 0.0 | 5.0 | 9.13 | 0.69 | 9.82 | 0 | 11.9 |
| baseline | track_w1.0_b0.4 | +0.29 | 0.0 | 5.0 | 9.13 | 0.69 | 9.82 | 0 | 11.9 |
| all_on | track_w1.0_b0.3 | +0.39 | 0.0 | 5.0 | 9.13 | 1.04 | 10.18 | 0 | 21.6 |
| all_on | track_w1.0_b0.4 | +0.29 | 0.0 | 5.0 | 9.13 | 1.04 | 10.18 | 0 | 21.6 |

**해석**
- 카메라 구간은 정상 통과하고, 덕트가 다시 시작되는 오른쪽 반원 중간(s≈9.13)에서 LiDAR 로 넘어간다.
- 전환 후 0.7~1.0 m 안에 **안쪽 덕트 시작 끝단**에 부딪힌다 (상자보다 훨씬 앞 → b0.3/b0.4 결과 동일).
  카메라 구간은 안쪽 덕트도 없어 인필드가 열려 보이고, gap follow 가 그 열린 공간(커브 안쪽)을 최대 gap 으로 골라 안쪽으로 꺾음.
- 즉 **전환 직후 커브 안쪽 열린 공간 처리**가 1순위 문제. 후보: 전환 직후 일정 거리 중심 유지/조향 제한,
  앞쪽 좁은 ROI, 목표점을 가장 먼 점 대신 gap 중앙으로, 양쪽 벽 중앙 유지(wall follow) 혼합.

![w1.0 b0.4](figures/traj_mission_track_w1.0_b0.4.png)

다른 맵: [w1.0_b0.3](figures/traj_mission_track_w1.0_b0.3.png). 점선 = 중심선 추종(카메라 대용), 실선 = gap follow, ▲ = LiDAR 전환점, × = 충돌.

### 4-2. 전환 구간 대책 1차: `use_pp_steer` (2026-11-19)

**원인**: 전환 직후(오른쪽 반원 안)에도 가장 먼 점은 안쪽 벽 접선 방향(α≈38~49°)에 생긴다. 수업 방식은 조향 = α 라서
24°(최대)로 꺾고, 회전 반경 0.74 m 로 안쪽 덕트를 파고든다 (필요 조향은 약 9°).
**대책**: 목표점 (각도 α, 거리 ld) → pure pursuit 조향 `atan(2·wheelbase·sin α / ld)`, ld 는 [`pp_lookahead_min`, `pp_lookahead_max`] 로 제한.
예: α=38°, ld=3.15 m → 7.5°.

**조합 탐색** (all_on + use_pp_steer, 첫 LiDAR 구간만, 맵당 10회, `sim_tools/results/pp_grid_section.csv`, 24조합)

| pp_lookahead_max | disparity_margin | bubble_radius | b0.3 통과 / 최소 벽 거리 | b0.4 | b0.5 |
|---|---|---|---|---|---|
| 2.0 | 0.15 | 0.45 | 10/10 · 0.057 | 10/10 · 0.040 | 0/10 |
| 2.25 | 0.15 | 0.45 | 10/10 · 0.063 | 10/10 · 0.028 | 0/10 |
| 2.25 | 0.10 | 0.45 | 10/10 · 0.040 | 10/10 · 0.024 | 0/10 |
| 2.5 | 0.15 | 0.45 | 10/10 · 0.040 | 10/10 · 0.020 | 0/10 |
| 2.0 | 0.10 | 0.45 | 10/10 · 0.040 | 10/10 · 0.020 | 0/10 |

(최소 벽 거리는 맵당 10회의 중앙값. `bubble_radius` 0.30 은 b0.4 에서 대부분 실패, `disparity_margin` 0.05 는 대부분 실패.
`pp_lookahead_max` 1.5 / 3.0 은 0/10. **b0.5(한계)는 모든 조합 실패**)

**상위 5개 3바퀴 미션 재측정** (맵당 10회, `sim_tools/results/pp_top5_3laps.csv`. 전환 구간 = 전환 후 3 m)

| ld_max / margin / bubble | 맵 | 완주 | 3바퀴 시간 평균 | 2·3바퀴 랩 평균 | 전체 최소 벽 거리 (최소/중앙) | **전환 구간 최소 벽 거리 (최소/중앙)** |
|---|---|---|---|---|---|---|
| 2.0 / 0.10 / 0.45 | b0.3 | 10/10 | 87.8 s | 29.18 s | 0.028 / 0.040 | 0.134 / 0.141 |
| 2.0 / 0.10 / 0.45 | b0.4 | 10/10 | 90.6 s | 30.11 s | 0.020 / 0.020 | 0.134 / 0.141 |
| 2.0 / 0.15 / 0.45 | b0.3 | 10/10 | 88.6 s | 29.46 s | 0.057 / 0.057 | 0.161 / 0.165 |
| 2.0 / 0.15 / 0.45 | b0.4 | 10/10 | 91.1 s | 30.27 s | 0.020 / 0.028 | 0.152 / 0.152 |
| **2.25 / 0.15 / 0.45** | b0.3 | 10/10 | 92.1 s | 30.63 s | 0.060 / 0.060 | **0.215 / 0.215** |
| **2.25 / 0.15 / 0.45** | b0.4 | 10/10 | 94.6 s | 31.44 s | 0.028 / 0.028 | **0.209 / 0.215** |
| 2.25 / 0.10 / 0.45 | b0.3 | 10/10 | 91.3 s | 30.35 s | 0.040 / 0.040 | 0.206 / 0.213 |
| 2.25 / 0.10 / 0.45 | b0.4 | 10/10 | 95.0 s | 31.58 s | 0.020 / 0.020 | 0.209 / 0.213 |
| 2.5 / 0.15 / 0.45 | b0.3 | 10/10 | 95.5 s | 31.77 s | 0.040 / 0.040 | 0.241 / 0.242 |
| 2.5 / 0.15 / 0.45 | b0.4 | 10/10 | 98.7 s | 32.82 s | 0.020 / 0.020 | 0.020 / 0.040 (mode_drops 30) |

- 최대 속도 1.0 m/s (params.yaml 그대로). 랩 ≈ 30 s → 3바퀴 ≈ 90~95 s, 공지 제한 5분 안
- **전환 구간 목표(최소 10 cm)는 pp_steer 튜닝만으로 달성**: ld_max 2.0~2.25 는 13~21 cm. 후보 = 2.25 / 0.15 / 0.45
- ld_max 2.5 는 b0.4 에서 LiDAR 구간 안 VISION 복귀(mode_drops)가 생기고 전환 구간 여유도 2 cm → 제외
- **남은 문제: 전체 최소 벽 거리 2~6 cm** — 전환 구간이 아니라 상자 옆. b0.4 는 3번째 상자(왼쪽 반원 출구 안쪽 벽, s=22.68) 옆을
  지날 때 바깥 벽까지 2.8 cm, b0.3 은 1·2번째 상자 부근 6 cm. 벽 거리는 맵 해상도 2 cm 단위
- b0.5(틈−차폭 +0.19 m)는 아직 통과 못 함

![pp_steer](figures/traj_mission_pp_track_w1.0_b0.4.png)

## 실험 계획 메모 (E0~E3 중 정해진 것)

- **E0 실차 실측**: 차폭·길이·wheelbase (지금 0.31 / 0.58 / 0.33 은 f1tenth_gym 기본값 = 임시값)
- **E2 ablation** (스위치 하나씩 끄고/켜서 기준선 대비): `use_preprocess`, `use_disparity`, `use_speed_control`,
  `use_steer_rate_limit`, **`use_pp_steer`(전환 구간 대책)**.
  지표: 완주(바퀴 수·완주 점수), 랩타임, 전체 최소 벽 거리, **전환 구간 최소 벽 거리(`trans_min_clearance`)**, 조향 변화율, 계산 시간
- **E3 강건성** (예정, 아직 안 돌림): /scan 거리 노이즈 ±1~5 cm, 점 누락 5~20 %(0으로), 제어 지연 50~150 ms.
  **pp_steer ON 상태로도** 돌릴 것. `eval_gap_follow.py --range-noise / --dropout / --delay`

## 5. ROS 로 확인 (rviz)

VS Code(snap) 터미널에서는 rviz 가 죽는다 → **일반 터미널(Ctrl+Alt+T)**.

```bash
deactivate 2>/dev/null; conda deactivate 2>/dev/null   # venv/conda 켜져 있으면 끄기
source /opt/ros/humble/setup.bash
cd ~/sim_ws && colcon build --symlink-install --packages-select gap_follow team1_bringup
source ~/sim_ws/install/setup.bash
ros2 launch team1_bringup sim_track_launch.py \
  map:=track_w1.0_b0.4 sx:=4.9775 sy:=0.2989 stheta:=1.7208 \
  overrides:=$HOME/sim_ws/src/2026_AEL_Team1/team1_bringup/config/sim_baseline.yaml
```

- `map:=` team1_bringup/maps 안 이름(확장자 없이) 또는 확장자 없는 절대경로 (예: `map:=$HOME/sim_ws/src/f1tenth_gym_ros/maps/levine`)
- `sx sy stheta` 출발 자세 [m, m, rad]. 위 값은 카메라 구간 끝(`team1_bringup/maps/<맵>_meta.yaml` 의 `lidar_start`). ROS 경로엔 mode_manager·카메라가 없어 gap follow 가 처음부터 제어하므로 LiDAR 구간 입구에서 출발. 미션 평가 출발점은 `start`(카메라 구간 안)
- `overrides:=` params.yaml 위에 덮어쓸 파일. 기능 전부 on 은 `sim_all_on.yaml`, 생략하면 params.yaml 그대로(실차 설정)
- `rviz:=false` rviz 없이, `gap_follow:=false` 시뮬만 띄우고 노드는 따로 실행
- 이 launch 는 f1tenth_gym_ros 의 `config/sim.yaml` 을 읽고 map_path·sx·sy·stheta 만 덮어쓰므로 **sim.yaml 수정 불필요**.
  (f1tenth_gym_ros 의 `gym_bridge_launch.py` 를 직접 쓸 때만 `~/sim_ws/src/f1tenth_gym_ros/config/sim.yaml` 의
  `map_path`(45줄), `sx`/`sy`/`stheta`(52~54줄)를 고쳐야 함)
- 맵 파일을 지우거나 이름을 바꾼 뒤 빌드가 `can't copy ... doesn't exist` 로 실패하면
  `rm -rf ~/sim_ws/build/team1_bringup ~/sim_ws/install/team1_bringup` 후 다시 빌드 (깨진 symlink)
- 참고: ROS 경로는 LiDAR 250 Hz 로 제어(평가 스크립트는 실차와 같은 20 Hz)라서 궤적이 평가 결과와 다를 수 있다.
  또 f1tenth_gym_ros 는 벽에 닿아도 차를 멈추지 않으므로(통과함) rviz 에서 충돌 여부를 눈으로 확인할 것
