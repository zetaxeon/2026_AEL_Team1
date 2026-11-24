# Gap follow 시뮬 평가 (구간2 LiDAR)

> ⚠ **실차 사용 금지** (2026-11-22) — gap_safe(center + fixed + half_width 0.20 + pp_lookahead_max **1.5**)·gap_fast(같은 설정 + max_speed 1.5)는 **시뮬 결과만** 있음 (7-5).
> 점 50 % 누락(실차 TEA 추정 수준, 실측 전)·30 % burst 에서 0/5, bag 재생 확인 전.
> 차 길이는 제품 사양값 0.568 m(실측 아님), 뒷축→앞 0.446 은 앞뒤 대칭 가정 → **TODO: 앞쪽 실측 후 다시 확인.**

> 작성: 2026-11-19, 브랜치 `brian/gap-follow`. 수치는 전부 시뮬(f1tenth_gym) 결과.
> 차 크기: 처음엔 0.58×0.31 m(f1tenth_gym 기본값)로 평가. 11/19 에 폭 0.31·휠베이스 0.33 실측, 11/22 에 길이 0.568(사양값) 반영 (7-2, 7-5).

## 1. 기준선 = 수업 흐름을 재구현한 기준선 (수업 학생용 템플릿 기반)

`algorithm: baseline` (`core.compute_drive_baseline`) = 수업 흐름을 재구현한 기준선(수업 학생용 템플릿 기반). 흐름: 전처리 → 버블 → 최대 gap → 목표점 → 조향/속도.
원본은 수업 실습 레포 `ailab-hanyang/2026_lecture_ailab_wall_gap_follow` 의 `gap_follow/reactive_node.py` 인데, 빈칸(`____`) 64곳이 있는 **학생용 템플릿**이라
주석대로 빈칸을 채워 다시 짰다(완성 코드가 아님). 같은 스캔 4111개에서 템플릿과 조향·속도가 같음 (`sim_tools/check_baseline_template.py`).
다른 점: 빈칸 해석(버블 끝 +1, 두 번째 속도 조건 = 급코너), 유효 점 없으면 정지, `max_speed` 상한 — 아래 표, docs/upgrade_summary.md
토글은 무시된다. 시뮬 기준선 설정 파일: `team1_bringup/config/sim_baseline.yaml`.
(4장 결과는 `pp-steer-v1` 태그 시점 구현 — 토글이 수업 흐름 위에 붙던 방식. 지금 improved 흐름은 6장)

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

각 맵이 시험하는 것 (상자 3개는 모두 벽에 붙어 있음: 바깥 벽 / 안쪽 벽 / 커브 안쪽 벽):
- **track_w1.0_b0.3**: 상자 옆 한쪽 여유 19.5 cm. 알고리즘이 기본적으로 통로·커브·전환을 지나가는지
- **track_w1.0_b0.4**: 한쪽 여유 14.5 cm. **기본 시험 맵** (실험 3~5)
- **track_w1.0_b0.5**: 한쪽 여유 9.5 cm (< 차폭+양쪽 10 cm). 한계 시험만. "통로를 반쯤 막는 wallbox" 배치와 같아서 wallbox 맵은 따로 만들지 않음
- **track_w0.8_b0.4 / w1.2_b0.4**: 통로 폭 변화 (좁은 통로에서 옆 벽 감속·틈 폭 기준, 넓은 통로에서 중앙 유지)
- **levine_closed**: 수업 맵. 기준선 동작 확인용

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
python3 sim_tools/eval_gap_follow.py -n 10 --trace --tag safe --overrides team1_bringup/config/gap_safe.yaml \
  --maps track_w1.0_b0.3 track_w1.0_b0.4
python3 -I sim_tools/plot_traces.py --map track_w1.0_b0.4 --out docs/figures/traj_mission_track_w1.0_b0.4.png \
  --trace baseline=sim_tools/results/baseline_track_w1.0_b0.4_0_trace.csv \
  --trace all_on=sim_tools/results/all_on_track_w1.0_b0.4_0_trace.csv
```
(`plot_traces.py` 만 `python3 -I`: `~/.local` matplotlib 이 numpy≥1.23 을 요구해 시스템 numpy 1.22 와 충돌. `eval` 은 `-I` 금지 — f110_gym 이 `~/.local` 에 있음)

## 4. 결과 (2026-11-19, 미션 평가, 각 10회)

- baseline = `sim_baseline.yaml` (스위치 전부 off, 최대 1.5 m/s) / all_on = `sim_all_on.yaml` (스위치 전부 on, **튜닝 전 기본값**, 최대 1.0 m/s) — `sim_all_on.yaml` 은 지금 브랜치에서 삭제됨, `pp-steer-v1` 태그 안에만 있음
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

**재현 (`pp-steer-v1` 태그)** — 지금 브랜치는 improved 흐름으로 바뀌어서 `sim_all_on.yaml`·`disparity_margin` 이 없다(아래 명령의 `sim_all_on.yaml` 은 태그 worktree 안 파일). 태그를 따로 꺼내서 실행:

```bash
cd ~/sim_ws/src/2026_AEL_Team1
git worktree add /tmp/pp-steer-v1 pp-steer-v1 && cd /tmp/pp-steer-v1
# 조합 탐색 (첫 LiDAR 구간, 맵당 10회) → pp_grid_section.csv. 24조합 = ld {1.75,2.0,2.25,2.5} × dm {0.05,0.10,0.15} × br {0.30,0.45}
for ld in 1.75 2.0 2.25 2.5; do for dm in 0.05 0.10 0.15; do for br in 0.30 0.45; do
python3 sim_tools/eval_gap_follow.py -n 10 --section-only --tag ld${ld}_dm${dm}_br${br} \
  --overrides team1_bringup/config/sim_all_on.yaml \
  --set use_pp_steer=true pp_lookahead_max=${ld} disparity_margin=${dm} bubble_radius=${br} \
  --maps track_w1.0_b0.3 track_w1.0_b0.4 track_w1.0_b0.5
done; done; done
# 상위 5개 3바퀴 (맵당 10회) → pp_top5_3laps.csv. 추천 조합:
python3 sim_tools/eval_gap_follow.py -n 10 --tag ld2.25_dm0.15_br0.45 \
  --overrides team1_bringup/config/sim_all_on.yaml \
  --set use_pp_steer=true pp_lookahead_max=2.25 disparity_margin=0.15 bubble_radius=0.45 \
  --maps track_w1.0_b0.3 track_w1.0_b0.4
cd - && git worktree remove /tmp/pp-steer-v1
```
(태그별 csv 를 합친 것이 `sim_tools/results/pp_grid_section.csv`, `pp_top5_3laps.csv`. 나머지 4개 조합은 `--set` 의 ld/dm 만 바꿈.
11/19 확인: b0.4 2회를 다시 돌려 3바퀴 시간·최소 여유·전환 구간 최소가 csv 와 소수점까지 같음)

## 실험 계획 (11/19 지시 기준, improved 흐름 — 아직 안 돌림)

비교 실험 1회 = 트랙 1바퀴(`--laps 1`), 조건당 5회. 최종 후보만 3바퀴. 지표: 완주율, 랩타임, 전체 최소 벽 거리,
전환 구간 최소 벽 거리(`trans_min_clearance`), 조향 떨림(`steer_rate_mean`, `steer_step_max`), 계산 시간.

- **E0 실차 실측**: 차폭·길이·wheelbase (지금 0.31 / 0.58 / 0.33 은 f1tenth_gym 기본값 = 임시값)
- **기준선 비교**: baseline vs improved(기본값) — b0.3 / b0.4 / b0.5 / w0.8_b0.4 × 5회
- **E2 개선 효과** (b0.4, 5회): ① improved + 토글 전부 off (틈 폭 기준·center 목표 효과만) → ② +`use_preprocess`
  → ③ +`use_disparity` → ④ +`use_pp_steer` → ⑤ +`use_steer_rate_limit` → ⑥ +`use_speed_control` (누적)
- **파라미터 비교** (b0.4, 5회, improved 기본값에서 하나만 바꿈): `disparity_mode` fixed/adaptive,
  `half_width` 0.15/0.20/0.25, `target_mode` furthest/center/**balanced**, `bp_ref` near/current,
  **`gap_threshold_mode` fixed/relative**
- **E3 강건성 (도메인 랜덤화)** (gap_safe, b0.4, 5회, 하나만 바꿈): 거리 노이즈 σ 0 / 0.02 / 0.05 m (`--range-noise`),
  점 누락 0 / 30 / 50 % (`--dropout`, 누락 점은 0. 유효 점 절반 정도는 11/19 정지 상태 관찰 — 추정, 실측 전), 조향 명령 지연 0 / 50 / 100 ms (`--delay`).
  pp_steer 는 improved 기본값에서 ON
- **최종**: gap_safe, gap_fast 각각 3바퀴 × 5회
- **실측 bag 재생**: bag 생기면. `ros2 launch team1_bringup bag_replay_launch.py bag:=<bag 디렉터리>`

## 6. improved 흐름 (11/19 2차 설계)

`algorithm: improved` (`core.compute_drive_improved`). 각도는 항상 angle_min·angle_increment·len(ranges) 로 계산.

| 단계 | 함수 | 토글 | 내용 |
|---|---|---|---|
| 1 값 정리 | `sanitize` | `use_preprocess` | 0·0.15 m 미만·nan → NaN(모름), inf·`max_range`(5 m) 이상 → max_range(빈 공간) |
| 2 구멍 보간 | `interp_short_gaps` | `use_preprocess` | 연속 NaN ≤ `max_fill_gap`(5) 만 선형 보간. 긴 구멍·가장자리는 NaN 유지 |
| 3 중간값 | `nan_median_filter` | `use_preprocess` | 창 5, NaN 무시. 원래 NaN 은 유지 |
| 4 ROI | `roi_slices` | `use_preprocess` | safety ±120°(5·7단계), select ±90°(6단계). 끄면 select 하나 |
| 5 끊김점+확장 | `find_breakpoints`, `extend_corners` | `use_disparity` | adaptive: d > r_ref·sinΔφ/sin(λ−Δφ)+3σ (λ 10°, σ 0.03, `bp_ref` near=min(r_i,r_i+1) / current=r_i+1). fixed: \|Δr\| > 0.30. 가까운 쪽 거리로 먼 쪽 ceil(atan(`half_width`/r)/Δφ) 점을 np.fmin 으로 덮음 |
| 6 틈 선택 | `find_gaps`, `select_gap`, `choose_target` | `use_pp_steer`(조향) | 틈 = 거리 ≥ 기준 연속 구간, NaN·미만에서 끊김. 기준 `gap_threshold_mode`: fixed = `gap_threshold`(1.0 m) / **relative(기본)** = max(`gap_threshold_min` 1.0, select 범위 최대 거리(확장 전) × `gap_threshold_ratio` 0.5). 실제 폭 = 각도 폭 × 최소 거리 ≥ `min_gap_width`(0.31) 중 최대. 목표 `target_mode` furthest / center / balanced. 후보 없으면 가장 먼 방향 `min_speed`, 정면 < `stop_dist`(0.35) 일 때만 정지 |
| 7 평활화·속도 | 노드 `limit_steer_rate`, `speed_control` | `use_steer_rate_limit`, `use_speed_control` | 조향각·정면 거리·**측면 거리**(\|θ\| ≥ 45° 점의 LiDAR 거리 − 차폭/2 < `side_slow_dist`)로 감속 |

참고(아이디어만, 코드 복사 없음): ForzaETH race_stack `perception/detect.py`, HMCL-UNIST UNICORN
`perception/src/detect.cpp`·`controller/ftg/ftg.py` (package.xml MIT, 루트 LICENSE 없음). 두 곳 모두 기준 거리로 **현재 점 r_i** 를 씀.

**설계 점검 (단위 테스트 `test_balanced_*`, `test_center_aims_into_box_*`)** — 통로 1.0 m, 오른쪽 벽에 붙은 상자(b0.4, 남은 틈 0.6 m),
차는 통로 중앙. 목표 방향 직선이 상자 옆을 지날 때 차 옆면 기준 여유 [m] (상자 쪽 / 벽 쪽). 직선 근사라 실제 pure pursuit 호와는 다름.

| 상자 앞면까지 | half_width | furthest | center | balanced |
|---|---|---|---|---|
| 0.4 m | 0.15 / 0.20 / 0.25 | −0.023/0.280, −0.003/0.242, 0.022/0.192 | 0.066/0.103, 0.080/0.076, **0.093/0.048** | 0.033/0.170 (hw 무관) |
| 0.7 m | 0.15~0.25 | −0.005~0.045 / 0.27~0.19 | 0.095/0.109 | 0.073/0.144 |
| 1.0 m | 0.15~0.25 | 0.013~0.057 / 0.25~0.19 | **−0.058/0.347** | 0.105/0.121 |
| 1.3 m | 0.15~0.25 | 0.033~0.067 / 0.23~0.19 | **−0.059/0.348** | 0.130/0.103 |

- center 는 half_width 가 클수록 벽 쪽으로 쏠림 (0.4 m 에서 hw 0.25 → 벽 쪽 4.8 cm)
- **center 의 한계 (fixed 기준)**: 상자까지 거리 ≥ `gap_threshold` 이면 상자 점도 틈에 들어가 틈이 좌우 대칭 → 정면(상자)을 가리킴 (여유 < 0).
  상자가 1 m 안에 들어와야 틈에서 빠진다 → **`gap_threshold_mode: relative` 추가 (기본)**. 위 표는 fixed 기준

relative(ratio 0.5, 직선에서 기준 2.5 m) 점검 — 각 칸 center / balanced 의 (상자 쪽/벽 쪽) 여유, **F = 틈 후보 없음(가장 먼 방향 min_speed)**:

| half_width | 0.4 m | 0.7 m | 1.0 m | 1.3 m | 1.8 m |
|---|---|---|---|---|---|
| 0.15 | −0.00/0.24 · 0.03/0.18 | 0.03/0.21 · 0.07/0.14 | 0.07/0.18 · 0.11/0.11 | 0.10/0.15 · 0.13/0.10 | 0.15/0.09 · 0.00/0.27 |
| 0.20 | F 0.00/0.24 | F 0.01/0.24 | 0.08/0.15 · 0.11/0.11 | 0.11/0.13 · 0.13/0.10 | 0.18/0.06 · 0.05/0.22 |
| 0.25 | F 0.02/0.19 | F 0.04/0.19 | F 0.06/0.19 | F 0.07/0.19 | F 0.11/0.14 |

- relative 로 1.0~1.8 m 에서 center 가 상자를 피함 (fixed 는 −0.06)
- **relative + half_width 0.25 는 상자 앞에서 계속 F**: 상자 옆 틈을 2.5 m 이상 거리에서 재면 각도 폭 × 거리가 0.26 m < `min_gap_width` 0.31.
  F 동작(가장 먼 방향, 저속)이라 여유는 양수지만 느려짐. half_width 0.25 는 임시값 — 실험 4 에서 같이 봄
- balanced 는 상자가 `balance_lookahead`(1.5 m) 밖(1.8 m)이면 아직 상자를 안 봐서 상자 쪽 0.00~0.05
- balanced 는 상자가 `balance_lookahead`(1.5 m) 안에 있으면 좌우 여유를 맞춤. 대신 아주 가까울 때(0.4 m)는 앞쪽 벽까지 같이 보느라 상자 쪽 3.3 cm
- 계산 시간 (데스크탑, 1515점): center 1.1 ms, balanced 2.6 ms

**RViz 디버그**: `ros2 launch team1_bringup sim_gap_debug_launch.py [preset:=gap_fast map:=...]` (일반 터미널).
/scan 흰색, `/gap/scan_pre` 초록, `/gap/scan_ext` 빨강, 모서리 노란 구, 목표 파란 화살표(틈 후보 없으면 빨강).

캡처하면 좋은 장면 (보고서·Proposal용):
1. 첫 상자(바깥 벽) 2 m 앞: 초록(전처리)과 빨강(확장)이 상자 모서리에서 갈라지고 노란 구가 모서리에 찍힌 장면
2. 같은 장면 center vs balanced 목표 화살표 비교 (`ros2 param set /gap_follow target_mode balanced`)
3. 커브 안쪽 벽 상자(3번째) 옆을 지나는 순간 — 옆 벽 감속(`side_slow_dist`) 작동, 화살표가 바깥쪽
4. 카메라→LiDAR 전환 직후 커브 입구: 안쪽 벽 접선 방향 목표 + pp_steer 로 조향이 작게 나오는 장면
5. 직선 통로: 옆 벽에 노란 구가 없음 (adaptive 끊김점이 벽면을 모서리로 안 잡음)
6. `disparity_mode fixed` 로 바꿨을 때 먼 벽면에 생기는 가짜 모서리 (adaptive 와 비교)
7. 실차 bag 재생: 무효 점(0)이 섞인 /scan(흰색) vs 보간된 scan_pre(초록)
8. 틈 후보 없음(빨간 화살표) 장면이 나오면 — b0.5 상자 옆

## 7. improved 실험 결과 (2026-11-19, 1회 = 1바퀴, 조건당 5회, b0.4 기준)

결과 csv: `sim_tools/results/exp1119/` (지시서 기본값 = relative + balanced + half_width 0.25),
`sim_tools/results/exp1119_alt/` (보조: 같은 조건을 **center + fixed** 기준으로). 각 폴더 `summary.csv`.
평가 스크립트 수정 후 결과: 모드 전환 좌우 거리에서 0.15 m 미만(누락 점 0)을 버림 (실차 노드와 같게), 트랙 이탈(off_track) 판정 추가.
수정 전에는 dropout 시험에서 0 을 벽으로 봐서 LIDAR 모드가 유지되고, 카메라 구간에서 트랙 밖을 돌아도 "완주"로 셌음.

**지시서 기본값(relative + balanced + hw 0.25)은 거의 전부 첫 상자(바깥 벽, s≈13.7) 앞에서 충돌** — E2 ⓪~②만 그 전 커브(s≈10.8)에서 충돌.
기준선 비교·E2 ③~⑥·파라미터 비교·E3·최종 모두 0/5. 원인: 상자 옆 틈이 `min_gap_width` 미만 → 틈 없음 처리(min_speed, 가장 먼 방향) 또는
balanced 목표가 2.2 m 앞 6~8° → pure pursuit 조향 +2° 정도로 작아 0.2 m 비켜나지 못함 (`side` 가 0 으로 떨어짐).
단위 테스트의 직선 근사(차가 통로 중앙에서 직진)에서는 좋아 보였지만 실제 진입 자세에서는 반대 결과.

| 조건 (b0.4 1바퀴 5회) | 기본값(relative+balanced) | center+fixed 기준 |
|---|---|---|
| improved 기본 | 0/5 (s 13.7) | **5/5, 33.8 s, 최소 2.8 cm, 전환 20 cm** |
| target balanced / center / furthest | 0/5 / 0/5 / 0/5 | 0/5 / **5/5** / 0/5 |
| gap_threshold relative / fixed | 0/5 / 0/5 | 0/5 / **5/5** |
| half_width 0.15 / 0.20 / 0.25 | 0/5 ×3 | 5/5 (2.0 cm) / 5/5 (**4.0 cm**) / 5/5 (2.8 cm) |
| disparity fixed / adaptive | 0/5 ×2 | 5/5 (4.0 cm) / 5/5 (2.8 cm) |
| bp_ref current / near | 0/5 ×2 | 5/5 / 5/5 (같음) |

E2 (center+fixed 기준, 누적): ⓪ 전부 off 0/5 (s 17.7, 2번째 상자) → ① +preprocess 0/5 (s 17.7) → ② +disparity 0/5 (s 22.1, 3번째 상자)
→ ③ +pp_steer **5/5** 37.8 s → ④ +rate_limit 5/5 (③과 같음: 360°/s 에 안 걸림) → ⑤ +speed_control 5/5 33.8 s

E3 강건성 (gap_safe 를 center+fixed 로, b0.4): 노이즈 0.02 / 0.05 → 5/5 / 5/5 (조향 변화율 6.5 / 12.6 °/s),
점 누락 30 % / 50 % → 5/5 / **3/5** (50 %: 3번째 상자 s≈22.4 충돌), 지연 50 / 100 ms → 5/5 / 5/5

기준선 비교: baseline(수업) 은 4개 맵 모두 0/5 (전환 직후 커브 s≈9.8). improved(center+fixed) 는 b0.3 5/5 (33.3 s, 8.2 cm), b0.4 5/5,
b0.5·w0.8_b0.4 0/5 (s 13.7 / 13.4, 첫 상자)

최종 3바퀴 × 5 (b0.4, center+fixed): safe 5/5 100.9 s (최소 2.8 cm, 전환 20 cm) / fast 5/5 **74.8 s** (최소 4.0 cm, 전환 18 cm).
지시서 기본값 safe/fast 는 0/5.

**결정 (11/19): gap_safe·params.yaml = center + fixed + half_width 0.20.** gap_fast 도 fixed(gap_threshold 1.0)로 맞춤.
확인 (`sim_tools/results/exp1119_safe_v2/`, b0.4 3바퀴 × 5): safe 5/5 100.9 s, 최소 4.0 cm, 전환 18 cm / fast 5/5 74.8 s, 최소 4.0 cm, 전환 18 cm.
balanced·relative 는 남겨 두되 기본값에서 뺌 (목표점이 멀어 조향이 작게 나오는 문제, 고칠지 미정). b0.5·w0.8_b0.4 는 여전히 실패.

### 7-2. 실측 차량 치수 반영 (11/19)

실측: wheelbase 0.33 m, 차폭 0.31 m, 최대 조향 약 24°(셋 다 시뮬 기본값과 같음), **LiDAR 뒷축 앞 0.29 m · 바닥 위 0.13 m**. 차 길이는 아직 미측정(0.58 임시).
반영: pure pursuit 를 뒷축 기준으로 계산(`lidar_offset_x` 0.29), 시뮬 LiDAR 위치 0.275 → 0.29, 평가 충돌 외곽 중심을 뒷축 → 뒷축 + wheelbase/2 로 이동
(전에는 차 앞부분이 실제보다 16.5 cm 뒤에 있었음).

결과 (`exp1119_meas/`, `exp1119_meas_iso/`, b0.4): gap_safe 그대로(ld 2.25)는 3바퀴 4/5(3번째 상자 s≈22.6 충돌), 최소 여유 2.0 cm, 전환 10 cm,
강건성 지연 100 ms·노이즈 0.05·누락 30 % 가 2/5 로 떨어짐. 뒷축 기준이 되면서 같은 목표점에 대한 조향이 작아진 것이 원인.

| gap_safe 에서 바꾼 것 | 3바퀴 ×5 | 시간 | 최소 여유 | 전환 최소 |
|---|---|---|---|---|
| 그대로 (ld 2.25) | 4/5 | 106.6 s | 0.0 | 10 cm |
| `pp_lookahead_max` 2.0 | 5/5 | 102.5 s | 2.0 cm | 16 cm |
| `pp_lookahead_max` 1.75 | 5/5 | 99.3 s | 2.0 cm (중앙값 2.8) | 22 cm |
| `half_width` 0.25 | 0/5 | | | |
| `lidar_offset_x` 0 (예전 계산) | 5/5 | 100.7 s | 4.0 cm | 16 cm |

ld 2.0 의 1바퀴 강건성: 지연 100 ms 5/5, 노이즈 0.05 5/5, 누락 30 % 5/5, **누락 50 % 0/5 (첫 상자 s≈13.5)**.

### 7-3. pp_lookahead_max 1.75 확정 후 (11/19, b0.4 3바퀴 × 5회, `exp1119_ld175/`)

⚠ 차 길이 0.58 m 는 임시값. 평가 충돌 외곽(0.58 × 0.31, 중심 = 뒷축 + 0.165 m)이 바뀌면 아래 여유가 달라지므로 **차 길이 실측 후 다시 확인 필요**.

상자별 최소 벽 거리 `box1~3_clear` 추가 (차체 중앙이 상자 중심 ±0.6 m 일 때). `min_clear_s` = 전체 최소가 나온 진행 위치.

| 조건 (gap_safe) | 완주 | 3바퀴 | 전체 최소 (위치) | 상자1 / 2 / 3 | 전환 |
|---|---|---|---|---|---|
| **center (지금 safe)** | 5/5 | 99.3 s | 2.0 cm (s 13.5 = 상자1 진입) | 2.0 / 6.0 / **4.0** cm | 22 cm |
| balanced | **0/5** | | 상자3 충돌 (s 22.4) ※ | 4.0 / 4.0 / 0 cm ※ | 21.5 cm ※ |
| 지연 100 ms | 5/5 | 99.1 s | 2.8 cm (s 22.4) | 4.0 / 6.3 / 2.8 | 22 cm |
| 노이즈 σ 0.05 | 5/5 | 100.9 s | 2.0 cm | 2.0 / 6.0 / 2.8 | 22 cm |
| 누락 30 % random | 5/5 | 99.8 s | 2.0 cm | 2.0 / 6.0 / 4.5 | 20 cm |
| 누락 30 % burst(평균 5점) | **0/5** | | 상자1 충돌 | — | 22 cm |
| 누락 30 % grid | 5/5 | 99.3 s | 2.0 cm | 2.0 / 6.3 / 2.8 | 22 cm |
| 누락 50 % random | **0/5** | | 상자1 충돌 | — | 20 cm |
| 누락 50 % burst | **0/5** | | 상자1 충돌 | — | 12 cm |
| 누락 50 % grid | 5/5 | 99.3 s | 2.0 cm | 2.0 / 6.0 / 2.8 | 22 cm |
| balanced + 지연 100 ms / 노이즈 0.05 / 누락 30 % | 5/5 / 0/5 / 0/5 | 96.5 s | 2.0 cm | 2.0 / 6.0 / 2.8 | 24 cm |

- 3번째 상자(s≈22.6) 옆 여유: center 4.0 cm. **balanced 는 0/5** (유일하게 완주한 balanced + 지연 100 ms 도 2.8 cm) → balanced 로 개선 안 됨
- ※ **지금 코드 기준 (11/24, pp_lookahead_max 1.5·차 길이 0.568·scan_half_fov 135, `exp1124_proposal/`)**: gap_safe 에서 하나만 바꾸면
  balanced **0/5, 세 번째 상자(커브 안쪽 벽) s≈22.4 충돌**, relative **0/5, 세 번째 상자 s≈22.5~22.6 충돌** (상자1·2 는 통과).
  11/19 측정(ld 1.75, 차 길이 0.58)에서는 balanced 가 첫 상자 s 13.5 에서 충돌했음. 실패 위치만 달라졌고 0/5 결론은 같음
- 전체 최소(2 cm)는 3번째가 아니라 **첫 상자(바깥 벽) 진입** s≈13.5. 이전 "상자3 2 cm" 표현은 상자 구간을 뒷축 기준으로 재던 오류 (7-2 이전 표 포함)
- 누락은 **비율보다 패턴**이 결정적: 30 % 도 burst(연속 구멍)면 0/5, 50 % 도 grid(매 스캔 같은 각도)면 5/5.
  `max_fill_gap` 5 보다 긴 구멍이 상자 모서리를 가리면 5단계가 모서리를 못 잡는 것으로 추정 → 실측 패턴 확인이 먼저

**누락 시험 옵션**: `eval_gap_follow.py --dropout 0.5 --dropout-mode random|burst|grid [--dropout-burst 5]`.
**실측 패턴 확인**: `python3 sim_tools/scan_holes.py <bag> [--fov 120]` → 구멍 길이 히스토그램, `max_fill_gap` 5 가 덮는 비율, 매 스캔 같은 인덱스가 빠지는지.
11/19 기준 `~/bags` 없음, PC 안에 bag 파일 없음 → bag 확보 후 실행.

**50 % 누락 대책 후보 (제안만, 구현 안 함)**
1. *짧은 NaN 구멍 건너 비교*: 5단계에서 NaN 을 사이에 둔 두 유효 점(구멍 각도 폭 ≤ 예: 3°)도 이웃으로 보고, Δφ 를 구멍 폭만큼 키워
   d_max 를 계산 → 구멍 속에 숨은 모서리도 검출. 보간(2단계)과 달리 값을 꾸며내지 않음. burst 패턴에 효과 기대, 비용 작음
2. *직전 스캔 합치기*: NaN 인 점을 직전 1~2 스캔(50~100 ms, 1 m/s 에서 5~10 cm 이동)의 같은 각도 값으로 채움 (나이 제한, 가능하면 조향·속도로 이동 보정).
   random·burst 에 효과, grid(매 스캔 같은 각도)에는 효과 없음. 노드에 상태가 생김

**track_w0.8_b0.4 가 생긴 이유**: 지시받은 맵이 아니라 첫 커밋(`bf32b6c`)에서 `make_track_maps.py` 기본 5종을 만들 때 **통로 폭 민감도용으로 제가 추가**한 것.
공지에 통로 폭 치수가 없어 1.0 m 는 그림 비율로 어림한 가정값이라, 실제 덕트가 더 좁을 때(0.8 m)·넓을 때(1.2 m) 어떻게 되는지 보려는 목적.
w0.8_b0.4 는 상자 옆 틈 0.48 m(− 차폭 0.17)로 b0.5(0.50 m)보다 좁아 사실상 한계 시험. 지금 safe 로 0/5.

### 7-4. gap_fast 도 pp_lookahead_max 1.75 (11/19, b0.4 3바퀴 × 5회, `exp1119_fast/`)

⚠ **실차 사용 금지** 유지 (gap_safe 와 같은 이유 + max_speed 1.5). 차 길이 실측 후 다시 확인 필요.
gap_fast = gap_safe 설정 + `max_speed` 1.5 / `min_speed` 0.7 / `max_steer_rate_deg` 480 / `side_slow_dist` 0.20.

| 조건 (gap_fast) | 완주 | 3바퀴 | 전체 최소 (위치) | 상자1 / 2 / 3 | 전환 |
|---|---|---|---|---|---|
| ld 2.25 (이전 값, 실측 치수 반영 후) | 4/5 | 79.0 s (4회) | 0.0 (s 22.6 = 상자3 충돌) | 2.0 / 5.7 / **0.0** cm | **8 cm** |
| **ld 1.75 (지금 fast)** | **5/5** | **73.8 s** | 2.0 cm (s 13.5 = 상자1 진입, 중앙값 2.8) | 2.0 / 6.0 / 2.8 cm | 22 cm |
| 지연 100 ms | 5/5 | 73.6 s | 2.0 cm (s 22.6) | 4.5 / 6.3 / 2.0 | 22 cm |
| 노이즈 σ 0.05 | 5/5 | 74.6 s | 2.0 cm (s 13.5) | 2.0 / 6.0 / 2.8 | 20 cm |
| 누락 30 % random | 5/5 | 74.2 s | 2.0 cm (s 13.5) | 2.0 / 6.0 / 2.8 | 18 cm |
| 누락 30 % burst(평균 5점) | **0/5** | | 상자1 충돌 ×4 (s 13.5), 상자2 ×1 (s 17.9) | — | 22 cm |
| 누락 30 % grid | 5/5 | 73.8 s | 2.8 cm (s 13.5) | 2.8 / 6.0 / 2.8 | 20 cm |

- ld 2.25 → 1.75: 3바퀴 4/5 → 5/5, 상자3 여유 0 → 2.8 cm, 전환 8 → 22 cm. 시간도 79.0 → 73.8 s (11/19 이전 치수 기준 74.8 s 와 비슷)
- safe(7-3) 대비 약 25 s 빠르고 여유·강건성 경향은 같음: **burst 누락만 0/5** (safe 도 0/5) → 7-3 대책 후보·bag 확인이 먼저
- 참고(같은 실행의 다른 맵): w1.2_b0.4 5/5 72.1 s, w0.8_b0.4 0/5 (ld 2.25 도 0/5)

### 7-5. 차 길이 사양값 반영 + 첫 상자 여유 원인(#2) + pp_lookahead_max 1.5 (11/22)

**차 외곽**: Traxxas Slash 4X4 기본 차체, 전체 길이 0.568 m = **제품 사양값(실측 아님)**. 앞뒤 대칭 가정으로 뒷축→앞 0.446 / 뒷축→뒤 0.122.
`params.yaml` 의 `vehicle` 섹션(`car_front`, `car_rear`, `car_width`) → 평가 스크립트가 읽음 (`--car-front`/`--car-rear` 로 덮어쓰기 가능).
반영 후 safe/fast 재평가(`exp1122_carlen/`)는 7-3·7-4 와 거의 같음 (0.58 m·중심 0.165 → 0.568 m·중심 0.162).

**#2 첫 상자 진입(s≈13.5) 여유 2 cm 원인** (safe, 매 제어 주기 기록)
1. 오른쪽 반원(커브) 출구에서 차가 바깥 벽 쪽으로 약 9 cm 쏠림 — 첫 상자가 바깥 벽에 있고 커브 끝(s 12.28)에서 1.7 m 뒤
2. 틈 기준이 fixed 1.0 m 라 상자가 LiDAR 1.0 m 안에 들어와서야(s≈12.7) 틈이 0.45 m 로 좁아짐 — 그 전까지는 상자 점도 틈에 포함
3. 피하는 동안 pure pursuit 조향이 최대 9° 로 작음 (목표 1.4~1.7 m, 상한 1.75) → 0.2 m 비켜나는 데 거리가 모자람
4. 피하는 순간 속도가 0.6 → 0.94 m/s 로 오름: 정면 ±5° 는 상자 너머(4.5 m)를 보고, 측면 감속은 |θ| ≥ 45° 만 봄

후보 비교 (safe, b0.4 1바퀴 × 5, `exp1122_box1/`): **감속 쪽(측면 감속 거리·각도, 정면 범위)은 여유가 안 바뀜** — 저속에서는
경로가 조향으로만 정해지기 때문. `gap_threshold` 1.2~1.6, `half_width` 0.175/0.25, `pp_lookahead_min` 1.0 도 효과 없음.
**경로를 바꾼 건 `pp_lookahead_max` 를 낮춘 것뿐** (1.5: 상자1 2.8 → 4.5 cm).

3바퀴 × 5 확인 (b0.4, `exp1122_box1_3lap/`):

| 프리셋 | pp_lookahead_max | 완주 | 3바퀴 | 상자1 / 2 / 3 | 전환 | 조향 변화율 평균 / 주기당 최대 |
|---|---|---|---|---|---|---|
| safe | 1.75 (이전) | 5/5 | 99.3 s | 2.0 / 6.0 / 4.0 cm | 22 cm | 4.3 °/s / 7.5° |
| safe | **1.5 (지금)** | 5/5 | **96.1 s** | **4.0 / 6.0 / 7.2 cm** | 24.7 cm | 5.2 / 8.8 |
| safe | 1.25 | 5/5 | 93.3 s | 8.0 / 6.0 / **2.0** cm | 21.5 cm | 6.3 / 10.4 |
| fast | 1.75 (이전) | 5/5 | 73.8 s | 2.0 / 6.0 / 2.8 cm | 22 cm | 5.8 / 7.7 |
| fast | **1.5 (지금)** | 5/5 | **71.4 s** | **4.5 / 6.0 / 7.2 cm** | 24.7 cm | 6.8 / 8.8 |

1.5 강건성 (3바퀴 × 5, b0.4): safe·fast 모두 지연 100 ms·노이즈 0.05·누락 30 % random 5/5, 최소 여유 4.0~5.7 cm.
다른 맵: b0.3·w1.2_b0.4 5/5 (safe·fast).
**w1.2_b0.4 비교 (safe)**: mode_drops 1.75 / 1.5 모두 15회(매 회 3번, s≈23.3 커브 출구 — 넓은 통로에서 좌우 벽이 0.8 m 판정 밖으로 나감,
lookahead 와 무관), 전환 구간 최소 22.4 → **12.8 cm** (기준 10 cm 는 넘음), 전체 최소 6.3 → 8.2 cm. → 크게 나빠지지 않았다고 보고 1.5 로 변경.

조향 변화율: 평균 5 °/s 수준은 작음. 주기당 최대 8.8°(≈176 °/s)는 `max_steer_rate_deg` 360 °/s 안. **단 fast + 누락 30 % 는 주기당 24°
(≈480 °/s) 로 fast 한도(480)에 닿음** → 실차 bag 에서 확인 (#5).
남은 문제: 2~4 cm 는 맵 해상도 2 cm 의 1~2칸 차이. 누락 30 % burst·50 % random 0/5 는 그대로 (#3).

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
- `preset:=gap_safe|gap_fast|sim_baseline` config 안 프리셋, `overrides:=` 그 위에 덮어쓸 파일(절대경로). 생략하면 params.yaml 그대로(= gap_safe)
- `debug:=true rviz_config:=<파일>` 디버그 토픽. 한 번에 띄우려면 `sim_gap_debug_launch.py`
- `rviz:=false` rviz 없이, `gap_follow:=false` 시뮬만 띄우고 노드는 따로 실행
- 이 launch 는 f1tenth_gym_ros 의 `config/sim.yaml` 을 읽고 map_path·sx·sy·stheta 만 덮어쓰므로 **sim.yaml 수정 불필요**.
  (f1tenth_gym_ros 의 `gym_bridge_launch.py` 를 직접 쓸 때만 `~/sim_ws/src/f1tenth_gym_ros/config/sim.yaml` 의
  `map_path`(45줄), `sx`/`sy`/`stheta`(52~54줄)를 고쳐야 함)
- 맵 파일을 지우거나 이름을 바꾼 뒤 빌드가 `can't copy ... doesn't exist` 로 실패하면
  `rm -rf ~/sim_ws/build/team1_bringup ~/sim_ws/install/team1_bringup` 후 다시 빌드 (깨진 symlink)
- 참고: ROS 경로는 LiDAR 250 Hz 로 제어(평가 스크립트는 실차와 같은 20 Hz)라서 궤적이 평가 결과와 다를 수 있다.
  또 f1tenth_gym_ros 는 벽에 닿아도 차를 멈추지 않으므로(통과함) rviz 에서 충돌 여부를 눈으로 확인할 것
