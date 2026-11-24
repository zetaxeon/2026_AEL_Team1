# 구간2 LiDAR: 수업 방식에서 바꾼 것 (Proposal 요약)

- 우리 방식 = `gap_safe.yaml` (`pp_lookahead_max` 1.5, 최고 1.0 m/s)
- 수업 방식 = **수업 흐름을 재구현한 기준선** (`algorithm: baseline`). 원본은 수업 실습 레포
  `ailab-hanyang/2026_lecture_ailab_wall_gap_follow` 의 `gap_follow/reactive_node.py` 로, **빈칸(`____`) 64곳이 있는 학생용 템플릿**이다.
  강의자가 준 완성 코드가 아니라, 우리가 주석대로 빈칸을 채워 `core.py` 에 다시 짠 것이다. 다른 점:
  - 빈칸 해석 두 곳: 버블 끝 = 가장 가까운 점 + k + 1 (좌우 대칭), 두 번째 속도 조건(정면 < 2.5 m 또는 조향 > 20°) = 급코너 속도
  - 유효한 점이 없어 틈이 없을 때: 템플릿은 0번 빔(오른쪽 −90°, 조향은 −24° 로 잘림) 방향으로 감 → 우리는 정지 (안전용)
  - `max_speed` 상한을 항상 적용한다 (시뮬 1.5 = 수업 직선 속도라 결과 차이 없음)
  - 검증: 빈칸을 주석대로 채운 템플릿과 `compute_drive_baseline` 에 같은 스캔 4111개(시뮬 기록 1111 + 무작위 0·inf·nan 섞은 3000)를
    넣은 결과, 조향·속도가 모두 같았다. 다른 경우는 유효 점이 없는 스캔뿐이다 (`sim_tools/check_baseline_template.py`)
  - 평가 조건: 시뮬 평가는 제어 20 Hz(실차 TEA 주기)다. 수업 노드는 `/scan` 이 들어올 때마다 돈다
- 조건: f1tenth_gym 시뮬, 맵 `track_w1.0_b0.4` (통로 1.0 m, 상자 3개, 상자 옆 틈 0.60 m = 차폭 + 0.29 m), 출발 자세 랜덤 5회
- **카메라 구간은 시뮬에서 대체 주행**이다. lane_follow(카메라 차선)를 쓰지 않고, 평가 스크립트가 통로 중심선 위 1.0 m 앞 점을
  pure pursuit 로 따라간다(1.0 m/s, 맵의 실제 중심선 사용). 따라서 아래 수치는 **LiDAR 구간(gap follow)** 만 평가한 것이다.
  모드 전환은 실제 `mode_manager` 로직 그대로다 (좌우 벽 0.8 m 안 5스캔 연속 → LiDAR)
- 결과 csv: `sim_tools/results/exp1124_proposal/` (2026-11-24 main 코드). **전부 시뮬 결과이고 실차 결과는 아님**

## 1. 노드-토픽 구조 (실차)

![노드-토픽 구조](figures/node_graph_car.png)

- 타원 = 노드, 사각형 = 토픽 (rqt_graph 형식). 원본 `figures/node_graph_car.dot`, 벡터 `figures/node_graph_car.svg`
- 팀 노드 4개(색칠)는 2026-11-24 데스크탑에서 `team1_launch.py` + `deadman_gate` 를 실제로 띄워 `ros2 node info` 로 연결을 확인했다.
  점선 = 실차 전용 f1tenth_stack(데스크탑에 없음)이라 `car_bringup_launch.py`·params.yaml 주석을 기준으로 그렸다
- 흐름: `lane_follow` → `/drive_vision`, `gap_follow` → `/drive_lidar` → `mode_manager` 가 `/scan` 좌우 벽 거리로 하나를 골라 `/drive_auto`
  → `deadman_gate`(RB 누를 때만) → `/drive` → `ackermann_mux` (사람 조종 `/teleop` 이 항상 우선)
- 그림에서 뺀 것: `mode_manager` 의 수동 전환 입력 `/mode_override`, `lane_follow` 의 `/lane_follow/debug`, TF
- 시뮬 평가(`eval_gap_follow.py`)는 ROS 없이 같은 계산 함수(`core.py`, `switch_logic.py`)를 직접 부른다. rviz 확인용 `sim_track_launch.py` 는 `gap_follow` 만 띄워 gym bridge 의 `/scan` 을 받고 `/drive` 로 바로 보낸다 (mode_manager·deadman 없음)

## 2. 결과 (gap_safe)

| 항목 | 값 |
|---|---|
| LiDAR 구간 통과 | **15회 연속** (3바퀴 × 5회), 충돌 0, LiDAR 구간 중 모드 풀림 0 |
| 상자 1 / 2 / 3 최소 여유 | **4.0 / 6.0 / 7.2 cm** (15회 중 최소) |
| 전환 구간 최소 여유 | 24.7 cm |
| 점 30 % 무작위 누락 | 15회 모두 통과, 4.0 / 6.0 / 6.3 cm |

## 3. 기능을 하나씩 켰을 때 (ablation, 1바퀴 × 5회)

출발점 = improved 구조(틈 = 실제 폭 기준, 목표 = 틈 가운데)에서 토글 5개를 전부 끈 상태다. 한 단계씩 누적해서 켰다.

| 단계 | 결과 | 실패 위치 | 상자 1 / 2 / 3 여유 | 전환 구간 여유 | 조향 변화율 |
|---|---|---|---|---|---|
| ⓪ 전부 끔 | 0/5 | 두 번째 상자 (s 17.7) | 4.0 / 0 / — cm | 6.3 cm | 11.4 °/s |
| ① + 전처리 | 0/5 | 두 번째 상자 (s 17.7) | 4.0 / 0 / — | 7.2 cm | 10.6 |
| ② + 모서리 확장 | 0/5 | 세 번째 상자 (s 22.0) | 8.0 / 2.0 / 0 | 8.9 cm | 26.9 |
| ③ + pure pursuit 조향 | **5/5** | — | 4.5 / 6.0 / 7.2 | 24.7 cm | 4.5 |
| ④ + 조향 변화량 제한 | 5/5 | — | 4.5 / 6.0 / 7.2 | 24.7 cm | 4.5 |
| ⑤ + 속도 제어 (= gap_safe) | 5/5 | — | 4.5 / 6.0 / 7.2 | 24.7 cm | 5.0 |

## 4. 바꾼 것마다: 수업 방식 → 우리 방식 → 왜 → 효과

| # | 수업 방식 | 우리 방식 | 왜 바꿨나 | 효과 (위 ablation) |
|---|---|---|---|---|
| 틈·목표점 | 0보다 큰 최장 구간, 가장 먼 점 | 거리 ≥ 1.0 m 연속 구간 중 실제 폭(m)이 가장 넓은 틈, 틈 가운데 | 커브에서 가장 먼 점이 안쪽 벽 접선 쪽에 생겨 안쪽으로 파고듦 | ablation 출발점 (⓪). 이것만으로 커브는 지나고 두 번째 상자까지 감 |
| 전처리 | 0·nan → 0, 이동평균 | 0·0.15 m 미만 → NaN, 5점 이하 구멍만 보간, 중간값 필터, ±120°/±90° 범위 | 실차 TEA 는 점 절반 정도가 0 (11/19 정지 상태 관찰, 추정, 실측 전) → 0 을 벽으로 보면 안 됨 | 누락 없는 시뮬에서는 같음 (①). 30 % 누락에서 15/15 통과 |
| 모서리 확장 | 가장 가까운 점 하나에 버블 0.45 m | 거리가 크게 끊기는 곳마다 모서리 확장 0.20m (차 반폭 0.155m + 여유 약 4.5cm) 만큼 가림 | 상자 모서리가 안 부풀려져 모서리를 스침 | 두 번째 상자 통과 (실패 s 17.7 → 22.0), 상자 1 여유 4.0 → 8.0 cm (②) |
| 조향 | 조향 = 목표 각도 | pure pursuit `atan(2·L·sinα / ld)`, ld ≤ 1.5 m, 뒷축 기준 | 목표 각도 그대로면 과하게 꺾고 흔들림 | **0/5 → 5/5**, 전환 구간 여유 8.9 → 24.7 cm, 조향 변화율 26.9 → 4.5 °/s (③) |
| 조향 변화량 제한 | 없음 | 360 °/s 까지 | 실차 노이즈·누락으로 조향이 튀는 것 대비 | 시뮬에서는 한도에 안 걸려 차이 없음 (④, 안전장치) |
| 속도 | 조향·정면 거리로 3단계 | + 차 옆면~벽 거리로 감속, 틈이 없으면 저속으로 가장 먼 방향 | 상자 옆만 느리게, 직선은 빠르게 | 여유는 같고 직선 구간이 빨라짐 (⑤) |

## 5. 파라미터 선택 (gap_safe 에서 하나만 바꿈, 3바퀴 × 5회)

| 파라미터 | 고른 값 | 다른 값 | 근거 |
|---|---|---|---|
| 목표점 | center | balanced: **0/5**, 세 번째 상자 충돌 (s 22.4) | 목표가 멀어 조향이 작게 나옴 |
| 틈 기준 | fixed 1.0 m | relative: **0/5**, 세 번째 상자 충돌 (s 22.5~22.6) | 같은 이유 |
| `pp_lookahead_max` | **1.5** | 2.25: 상자 2.0/6.0/2.0 cm, 전환 10 cm · 1.75: 2.0/6.0/4.0 cm, 22 cm | 1.5: 4.0/6.0/7.2 cm, 24.7 cm (여유가 가장 큼) |
| `half_width` | 0.20 | 0.25: 0/5 (docs 7-2) | 너무 넓게 가리면 상자 옆 틈이 사라짐 |

## 6. 참고한 기법과 출처

코드는 복사하지 않았고 아이디어만 참고했다 (`core.py` 맨 위 설명). UNICORN 은 `~/ref/UNICORN` (HMCL-UNIST, 커밋 `8ce1ea5`, 해당 패키지 MIT) 에서 확인했다.

| 기법 (단계) | 참고 출처 | 근거 | 우리가 다르게 한 점 |
|---|---|---|---|
| 적응형 끊김점 (5) | ForzaETH race_stack `perception/detect.py`, UNICORN `perception/src/detect.cpp` | core.py, docs 6장, session_log 11/19 | 원래는 상대 차를 찾으려고 점을 묶는 기준인데, 상자 모서리 검출에 씀. 기준 거리 `bp_ref` 기본 `near` (두 스택은 현재 점) |
| λ 10°, σ 0.03 | UNICORN `opponent_tracker_params.yaml`, ForzaETH | params.yaml 주석 | 그대로 사용 |
| 틈 가운데 조준 (6) | UNICORN `controller/ftg/ftg.py` | core.py | 틈 = 거리 ≥ 1.0 m + 실제 폭 ≥ 0.31 m (UNICORN: 트랙 폭 절반 이상 + 가장 긴 구간) |
| 각도 단위 설정 (시야·평활화) | UNICORN `ftg.py` | core.py | 인덱스 하드코딩 금지 규칙과 같은 목적 |
| disparity 확장 (5) | 원조 출처 기록 없음 (UNICORN `ftg.py` 에 같은 기법) | 기법 이름만 기록 | 끊김 판정은 적응형, 모서리 확장 0.20m (차 반폭 0.155m + 여유 약 4.5cm) 만큼 `np.fmin` 으로 덮음 (UNICORN: 고정 기준) |
| pure pursuit 조향 (6) | 외부 출처 기록 없음 | 전환 직후 커브에서 최대로 꺾다 충돌한 원인 분석 (docs 4-2, `4783a15`) | 뒷축 기준(`lidar_offset_x` 0.29), lookahead ≤ 1.5 m |
| 속도 제어 (7) | 외부 출처 기록 없음 (출발점 = 수업 템플릿 계단식) | 상자 옆 여유 2~6 cm (session_log 11/19) | 차 옆면~벽 거리 감속 추가 |
| 조향 변화량 제한 (7) | 외부 출처 기록 없음 | 처음 기능 스위치에 포함 (`bf32b6c`) | UNICORN 은 지수 평활화 |
| 전처리 (1~3) | 외부 출처 기록 없음 | 실차 TEA 무효 점 절반 정도가 0 (11/19 정지 상태 관찰, 추정, 실측 전) | 무효 점을 "모름"(NaN)으로 둠 (UNICORN: 최대 거리로 바꿈) |
| 노이즈·지연·누락 평가 | 수업 3주차 sim-to-real (도메인 랜덤화) | session_log 11/19 | — |

ForzaETH 코드는 `~/ref` 에 없어 11/19 작업 기록에만 근거가 있다. 기록에는 없지만 흔히 인용하는 원 출처(쓰기 전 원문 확인 필요):
적응형 끊김점 — Borges & Aldon (2004, 2D range 직선 추출), pure pursuit — Coulter (1992, CMU 기술 보고서), disparity extender — F1TENTH 커뮤니티 (UNC 팀, 2019).

## 7. 남은 한계

- 시뮬 결과뿐이다. 카메라 구간은 대체 주행이고, 맵 치수는 공지 그림으로 어림한 값이다. 차 길이 0.568 m 는 제품 사양값(실측 아님)이다
- 더 좁은 틈(`b0.5`, 통로 0.8 m)에서는 실패한다
- 누락 패턴에 약하다. 30 % 연속 구멍(burst)이나 50 % 무작위 누락에서는 0/5 이다. 실차 bag 으로 패턴을 먼저 확인할 계획이다

## 8. 영상·재현

- `sim_tools/results/video/safe_demo.mp4` (66 s): gap_safe 단독. 카메라 구간(대체 주행) 5배속 → 모드 전환 → 상자 구간 클로즈업(목표점·LiDAR 점·상자별 최소 여유) → 30 % 누락 → 정리
- `sim_tools/results/video/safe_demo_short.mp4` (25 s, 7분 발표용): "카메라 구간 이후" 자막 1 s → 모드 전환 2.5 s → 커브 4배속 → 상자 구간 0.8배속(상자별 최소 여유) → 1 s 멈춤. 30 % 누락·정리 카드 없음 (`render --short`)
- `sim_tools/results/video/compare_baseline_vs_safe.mp4`: 이전에 만든 수업 원본과의 나란히 비교 영상 (참고용)

```bash
# 시스템 python3 (venv/conda 끄고)
E="python3 sim_tools/eval_gap_follow.py -n 5 --maps track_w1.0_b0.4 --out sim_tools/results/exp1124_proposal \
   --overrides team1_bringup/config/gap_safe.yaml"
$E --tag safe                                       # 3바퀴 × 5
$E --tag safe_drop0.3 --dropout 0.3                 # 30 % 무작위 누락
$E --tag abl3_pp --laps 1 --set use_steer_rate_limit=false use_speed_control=false   # ablation 예
python3 sim_tools/make_safe_demo.py record && python3 -I sim_tools/make_safe_demo.py render \
  --stats "LiDAR 구간 15회 연속 통과 (3바퀴 × 5회), 충돌 0|상자 최소 여유  4.0 / 6.0 / 7.2 cm  (상자 1 / 2 / 3)|점 30 % 무작위 누락에서도 15회 모두 통과 (최소 여유 4.0 / 6.0 / 6.3 cm)"
```
