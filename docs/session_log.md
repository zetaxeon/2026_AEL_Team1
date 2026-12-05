# 회차별 기록

> 보고서(25%)·Proposal(15%) 재료. 회차마다 기록 담당이 아래 형식으로 추가.
> 다른 팀과 정보 공유한 내용도 꼭 기록 (협력 가산점).

## 템플릿

### N회차 — YYYY-MM-DD
- **목표:**
- **참석 / 역할:** 코드 · 기록 · 측정/회수
- **바꾼 것 (파라미터·코드·하드웨어) / 이유:**
  | 항목 | 이전 | 이후 | 이유 |
  |---|---|---|---|
- **결과:** (완주 여부, 랩타임, 문제 장면, rosbag 파일명)
- **활용한 전공지식 / 수업 내용:**
- **다른 팀과 공유한 내용:**
- **다음 회차 할 일:**

---

### 1회차 — 차량 세팅 (모터·VESC·조향/ERPM 캘리브레이션·deadman·센서 마운트 고정)

---

### 시뮬 작업 — 2026-11-19 (LiDAR gap follow, 브랜치 `brian/gap-follow`)
- **목표:** 수업 Gap follow 의 한계(가장 가까운 점 하나에만 버블 → 앞 상자 모서리가 안 부풀려짐)를 1~7단계로 개선
- **바꾼 것 / 이유:**
  | 항목 | 이전 | 이후 | 이유 |
  |---|---|---|---|
  | 조향 | 목표 각도 그대로 | `use_pp_steer` pure pursuit (ld ≤ 2.25) | 전환 직후 커브에서 안쪽 벽 접선(α≈40°)을 보고 최대 조향 → 충돌. 태그 `pp-steer-v1` |
  | 구조 | 수업 흐름 + 토글 | `algorithm: baseline \| improved` | 기준선은 수업 원본 고정, 개선은 단계별 함수 |
  | 무효 점 | 주변 가까운 값으로 전부 채움 | 0 → NaN, 짧은 구멍(≤5)만 보간 | 긴 구멍을 장애물/빈 공간으로 꾸며내지 않음 |
  | 모서리 | 고정 0.30 m | 적응형 끊김점 (λ 10°, σ 0.03) | 먼 벽면 가짜 모서리 감소 (ForzaETH·UNICORN 아이디어) |
  | 틈 | 점 개수 최대 | 실제 폭(m) 최대, `gap_threshold` | 먼 곳의 좁은 틈을 넓게 보는 문제 |
  | 속도 | 조향·정면 | + 측면 거리(차 옆면) | 상자 옆 최소 여유가 2~6 cm 였음 |
  | 틈 없음 | 정지 | 가장 먼 방향 저속, 정면 < 0.35 m 만 정지 | 멈춰서 시간 잃는 것 방지 |
- **결과:** pp-steer-v1(이전 구현, ld 2.25): b0.3·b0.4 3바퀴 20/20 완주, 3바퀴 92~95 s, 전환 구간 최소 여유 21 cm, 상자 옆 최소 2.8 cm.
  b0.5 실패. improved 흐름은 단위 테스트 55개 통과, **시뮬 실험은 아직** (docs/gap_follow_sim.md 실험 계획)
- **설계 점검:** center 목표는 상자가 gap_threshold(1 m)보다 멀면 상자 쪽 정면을 가리킴 → `target_mode: balanced` 추가, 실험에서 비교
- **활용한 수업 내용:** AILAB 2주차 Gap follow, 3주차 sim-to-real(노이즈·지연 도메인 랜덤화)
- **다음 할 일:** 기준선 비교 → E2 누적 → 파라미터 비교(half_width, target_mode, bp_ref, disparity_mode) → E3 강건성 → safe/fast 3바퀴

### 시뮬 작업 — 2026-11-19 오후 (실측 치수 반영)
- 실측: wheelbase 0.33, 차폭 0.31, 최대 조향 약 24°, LiDAR 뒷축 앞 0.29 m · 바닥 위 0.13 m. 차 길이 미측정(0.58 임시, TODO)
- 바꾼 것: pp_steer 뒷축 기준(`lidar_offset_x` 0.29), 시뮬 LiDAR 0.29, 평가 충돌 외곽 중심 이동, `pp_lookahead_max` 2.25 → **1.75**(확정)
- 결과 (b0.4 3바퀴 ×5): safe 5/5 99.3 s, 전체 최소 2.0 cm(첫 상자 진입), 상자3 4.0 cm, 전환 22 cm. balanced 0/5.
  지연 100 ms·노이즈 0.05·누락 30 % random 5/5, 누락 30 % burst·50 % random 0/5, 50 % grid 5/5
- 다음: TEA bag 으로 구멍 길이 분포 확인 → 누락 대책(구멍 건너 비교 / 직전 스캔 합치기) 선택, 차 길이 실측 후 재확인

### 시뮬 작업 — 2026-11-22 (차 길이 사양값, #2 첫 상자 원인, pp_lookahead_max 1.5)
- 차 외곽: Traxxas Slash 4X4 제품 사양 전체 길이 0.568 m(실측 아님), 뒷축→앞 0.446 / 뒤 0.122 (대칭 가정). `params.yaml` `vehicle` 섹션으로 분리
- #2 원인: 커브 출구에서 바깥(상자 쪽)으로 쏠림 + 상자를 1.0 m 앞에서야 틈에서 뺌 + pp 조향이 작음. 감속 파라미터는 효과 없음
- 바꾼 것: `pp_lookahead_max` 1.75 → 1.5 (safe·fast). 이유: b0.4 3바퀴 상자 여유 safe 2.0/6.0/4.0 → 4.0/6.0/7.2 cm, 시간 99.3 → 96.1 s
- 걱정되는 점: w1.2 전환 구간 여유 22 → 13 cm, fast + 누락 30 % 에서 조향 변화가 한도 480 °/s 에 닿음 (#5 실차 확인)
- 새 이슈 #6: 시뮬 LiDAR(270°/1080) vs TEA 사양(300°/0.24°@20Hz) 차이. 실차 드라이버 설정 파일(lidar_tea.yaml)은 아직 없음

### 실차 준비 — 2026-11-24 (커밋 정리: 차 뒤 점 차단, 데드맨)
- 바꾼 것: `scan_half_fov_deg` 135.0 추가 (gap_follow·mode_manager). 이유: TEA 는 ±180° 라 차 뒤 부품(Jetson·안테나·케이지) 점이 잡힘 → 시뮬 ±135° 와 같은 범위만 사용
- 바꾼 것: `deadman_gate` 노드 + params.yaml `deadman_gate` 섹션(button 5 = RB, joy_timeout 0.5, cmd_timeout 0.3).
  자율주행 출력 `/drive_auto` → RB 누르는 동안만 `/drive`. `car_first_run.yaml` drive_topic `/drive` → `/drive_auto`, team1_launch `drive_out` 기본 `/drive_auto`
- 확인할 것 (현장): RB 버튼 번호 (`ros2 topic echo /joy --field buttons`), `scan_probe.py --near 0.35` 로 차체 점이 ±135° 안에 없는지

### Proposal 자료 — 2026-11-24 (수업 원본 vs gap_safe 비교, 비교 영상)
- 파라미터 변경 없음. 지금 main 코드로 b0.4 다시 평가 (`sim_tools/results/exp1124_proposal/`)
- 결과: 미션 3바퀴 × 5 — 원본 0/5 (전환 직후 커브 s≈9.8, 최고 1.0 m/s 로 낮춰도 같음) / gap_safe 5/5 96.1 s, 상자 4.0/6.0/7.2 cm.
  상자 직전(s 12.5) 출발 — 원본 0/5 (첫 상자 s 13.5) / gap_safe 5/5. 기능 하나씩 켜기: pp_steer 에서 0/5 → 5/5
- 도구: `eval_gap_follow.py --start-s`, `run_once(record=)`, `sim_tools/make_compare_video.py` (record → render)
- 정리: `docs/upgrade_summary.md`, 영상 `sim_tools/results/video/compare_baseline_vs_safe.mp4`
- (같은 날 추가) 발표 영상을 gap_safe 단독으로 다시 만듦: `sim_tools/make_safe_demo.py` → `sim_tools/results/video/safe_demo.mp4` (66 s). 비교 영상은 그대로 둠
- 30 % 무작위 누락 3바퀴 × 5 (`safe_drop0.3.csv`): 5/5, LiDAR 구간 15회 통과, 상자 4.0/6.0/6.3 cm
- `upgrade_summary.md` 는 ablation 중심으로 다시 씀, 카메라 구간 = 시뮬 대체 주행(중심선 pure pursuit) 명시
- docs 7-3: balanced·relative 를 지금 코드 기준(세 번째 상자 0/5)으로 고침
- (같은 날 추가) baseline 출처 확인: bf32b6c 의 `algorithm: baseline` 은 수업 레포 `2026_lecture_ailab_wall_gap_follow` 의 학생용 템플릿
  `reactive_node.py`(빈칸 64곳, ~/sim_ws/src 에 clone)를 주석대로 채워 재구현한 것. 같은 스캔 4111개에서 조향·속도 일치
  (`sim_tools/check_baseline_template.py`). 다른 점: 빈칸 해석 2곳, 유효 점 없을 때 정지, max_speed 상한. upgrade_summary 에 "수업 흐름을 재구현한 기준선" 명시
- (같은 날 추가) 7분 발표용 짧은 영상 `safe_demo_short.mp4` (25 s, `make_safe_demo.py render --short`). 상자 라벨이 화면 밖에서 사이드바에 겹치던 문제 수정 (기존 safe_demo.mp4 는 다시 만들지 않음)
- (같은 날 추가) 노드-토픽 구조도 `docs/figures/node_graph_car.{dot,png,svg}` (팀 노드 4개는 실제로 띄워 ros2 node info 로 확인), upgrade_summary 1장으로 추가

### 실차 준비 — 2026-11-24 (체크리스트 순서 조정, 인계 문서)
- `car_day_checklist.md` 순서: ① deadman → ② /scan·차체 점 → ③ bag + 누락 패턴(가장 중요) → ④ 조향 영점·최대각 → ⑤ 앞 범퍼 → ⑥ 상자 인식(정지) → ⑦ 0.5 m/s
- 고친 점: 브랜치 main, 시험 명령을 `/drive` 직접 pub → `/drive_auto` + RB (deadman_gate 가 `/drive` 에 항상 발행해서 섞임), 단계별 통과 기준,
  ⑥ 정지 인식 시험 추가(`max_speed:=0.0` + RB 안 누름), ④ servo_min/max 가 최대 조향을 막는지 확인 항목
- `docs/handoff_car_day.md`: 노트북 Claude Code 용 현재 상태·오늘 목적·판단 기준·하지 말 것
- (같은 날 추가) 문구만 정리, 값 변경 없음: half_width 0.20 = "모서리 확장 0.20m (차 반폭 0.155m + 여유 약 4.5cm)". TEA 무효 점 "절반 정도" 는 11/16 정지 상태 관찰(수치·bag 없음) → "추정, 실측 전" 표시. 오늘 ②③ 이 첫 실측
- (같은 날 추가) deadman 안전: `deadman_gate.joy_timeout` 0.5 → **0.3 s** (joy autorepeat 20 Hz = 6개분 여유). cmd_timeout 0.3 그대로.
  ackermann_mux 는 입력이 끊기면 0 을 보내지 않고 전달만 멈춤(f1tenth 기본 timeout 0.2 s 예상, 실차에서 확인) → deadman_gate 가 죽으면 VESC 자체 타임아웃에 달림.
  체크리스트 ① 에 끊김·노드 죽음 시험 a~d (pub kill / 수신기 분리 / 패드 전원만 끔 / deadman_gate kill) 추가

### 실차 준비 — 2026-11-25 (노트북 점검, 날짜 정정)
- 파라미터 변경 없음. 실차 테스트 11/25, Proposal 11/26
- 날짜 정정: TEA 무효 점 근거 "11/16" → **11/19** (Jetson `/scan`, scan_view.py: 1515점, 20 Hz, 정지 상태에서 약 절반이 0). 위의 기록 포함 전부 고침.
  비율은 눈대중 — 구멍 패턴은 아직 실측 전, Jetson `~/bags/e0_room_static` 이 있으면 그것부터 분석
- 노트북(WSL2): bag 분석 도구 정상(합성 bag), 토픽은 NAT 로 안 보인다고 보고 ssh 로 진행 → `docs/laptop_ssh_workflow.md`
- 체크리스트 0: Jetson 브랜치 main 확인, 수업 레포 `COLCON_IGNORE` 확인 추가 (이름 겹침 빌드 실패), 결과 폴더 이름 car1124 → car1125

### 실차 — 2026-11-25 (패드 확인, 워크스페이스 분리)
- 패드 F710 XInput (joy 노드만, VESC 없음): RB = buttons[5], LB = buttons[4] (각 3회). 왼쪽 스틱 axes[0]·[1], 오른쪽 좌우 axes[3],
  axes[2]·[5] 는 내내 +1.0 (트리거로 추정, 눌러보지 않음). `/joy` 평균 18.7 Hz
- 바꾼 것 (`joy_teleop_slow.yaml`): 조향 축 2 → **3** (default·human_control), deadzone 0.01 → **0.15**.
  이유: 축 2 는 가만히 있어도 +1.0 이라 LB 만 눌러도 0.34 rad 조향. 첫 메시지에서 axes[0]·[1] 약 0.10 → 0.1 m/s 전진 명령 가능
- 아직 확인 안 됨: 손 뗀 상태 20초 측정, 수정 후 LB + 중립에서 `/teleop` 속도 0·조향 0
- Jetson: 우리 레포를 `~/team1_ws` 에 따로 둠 (조원과 같이 쓰는 `~/f1tenth_ws` 는 그대로, 그 위에 겹침). `~/bags` 없음, 홈에 bag 없음
- 비교만, 값 변경 없음: 11/16 LiDAR 는 공식 TEA.yaml 로 실행 (우리와 range_min 0.01/0.15 만 다름). `manual_drive/steering_trim.json` −0.10 →
  servo 중립 0.4304 이면 조향 한계 계산값 왼쪽 13.2°·오른쪽 19.8° (실측 필요)
- 날짜 다시 정정: LiDAR 로 `/scan` 을 받은 날·무효 점 관찰 11/19 → **11/16** (사람 확인, Jetson 실행 로그도 11/16 뿐). 차량 치수 실측일 11/19 는 그대로

### 통합 launch·속도 상한 — 2026-11-25 (브랜치 lidar/integrate-launch, 노트북 시험만, 실차 전)
- 추가: `deadman_gate.max_speed` **0.5** (자율주행 최종 상한, 카메라·LiDAR 공통, 전·후진). launch `max_speed:=` 또는 `ros2 param set` 으로 1.0 까지.
  시작 값이 1.0 초과면 1.0, 음수·NaN 이면 0. 실행 중 1.0 초과는 거부. 속도·조향이 NaN·inf 면 정지. `/drive` 에는 속도·조향만 넘김.
  LB 사람 조종에는 적용 안 됨 (`joy_teleop_slow.yaml` scale 1.0)
- 추가: `team1_all_launch.py` = car_bringup + 카메라 드라이버 + team1_launch. 카메라 노드 이름·토픽은 인자 (`vision_*`, `image_topic`, `camera_*`)
- 바꾼 것: car_bringup `joy_config` 기본값 = `joy_teleop_slow.yaml` (f1tenth 기본은 조향 축 2·5 m/s).
  카메라 노드의 `/drive`·`/drive_auto`·`/ackermann_cmd`·`/ackermann_drive` 발행은 `/drive_vision` 으로 리매핑 (deadman_gate 우회 방지).
  `lidar_exec:=''` 는 ros2 launch 문법 오류 → `use_gap:=false`
- 결과 (노트북, 가짜 /joy·/drive_vision 1.5 m/s): RB 누름 → 0.5, `max_speed:=0.8` → 0.8, `3.0` → 1.0, RB 뗌 → 0, NaN → 0
- 아직: 실차 노드(f1tenth_stack·카메라·LiDAR)와 함께 띄우기. 지금 `lane_follow` 는 차선 인식이 TODO 라 명령을 안 보냄 → VISION 구간에서 정지

### 실차 — 2026-11-25 (LiDAR 수집·정지·단일 장애물 접근)

- [LiDAR 실차 인계](lidar_field_report_2026-11-25.md)에 하드웨어 값, Jetson 녹화 목록, 정지 원인과 재시험 절차를 정리했다.
- 2 m 직진 편차 약 3 cm로 기준을 통과했다. 첫 LiDAR 주행은 장애물 앞 약 0.93 m에서 유효 틈이 끊겨 정지했다. 조건부 누락 보정으로 해당 주행 녹화의 판단을 복구했고, 실제로 막힌 통로의 실시간 스캔 180개 모두에서 정지를 확인했다.
- 다음 회차에서 Jetson 연결과 RB 입력을 먼저 확인하고, 생수 묶음 하나를 둔 저속 실차 통과 및 측면 여유를 검증한다.
- 시뮬 평가용 `vehicle`의 뒷축 기준 앞 길이를 0.446 → 약 0.400 m, 뒤 길이를 0.122 → 0.135 m로 갱신했다. `stop_without_gap`은 필요한 시험에서 명시적으로 켜는 선택값이며, 보정 재생은 `sim_tools/replay_lidar_field.py`로 실행한다.

### 모서리 누락 대응 hole_mode — 2026-11-27 (브랜치 lidar/integrate-launch, 단위 테스트만, 시뮬 주행 전)
- 문제: 실차 TEA 는 상자 모서리 옆(먼 쪽)이 연속 0. `find_breakpoints` 는 NaN 을 낀 이웃 쌍을 건너뛰어 상자–벽 경계를 못 잡음
  → 확장(half_width) 이 안 걸림. 시뮬 burst 30 % 0/5(상자1 충돌) 의 원인 후보 (추정, 미확인)
- 추가 (기본 `hole_mode: none` = 기존 동작 그대로):
  - `bridge`: NaN 구멍(≤ `max_bridge` 20 점) 양끝 유효점을 비교해 |Δr| > `disparity_threshold`(0.3 m) 면 모서리 → 가까운 쪽 거리로 먼 쪽 확장 (구멍 포함)
  - `bridge_fill`: bridge + 구멍을 양끝 중 먼 값으로 채움 (확장 너머 구멍은 빈 공간으로). 확장이 상자 쪽을 덮으므로 안전 폭은 bridge 와 같음
  - 구멍 건너 비교는 adaptive 대신 fixed 기준: adaptive d_max 는 각도가 벌어질수록 커져 먼 상자(2.0 m vs 벽 3.6 m, 구멍 5°)를 놓침
- 시뮬 누락 모드 `--dropout-mode edge`: 깨끗한 스캔의 모서리(|Δr| > 0.3 m)마다 확률 `--dropout` 로 먼 쪽 `--dropout-burst`(평균, 0.5~1.5배) 점을 0 으로
- 테스트: `python3 -m pytest gap_follow -q` 75 통과. 정적 장면(상자 0.8 m, 모서리 먼 쪽 10 점 누락)에서 목표 각도 none −45.3° → bridge −51.3° (모서리에서 6° 더 멀어짐)
- 다음: 시뮬 비교 (기존·bridge·bridge_fill × edge 누락). 판단 지표 = 완주 수 + box1~3_clear

### hole_mode 시뮬 비교 · 시뮬 물리 step — 2026-11-27 (브랜치 lidar/integrate-launch)
- **시뮬 환경 문제 (먼저 읽기):** 이 노트북의 `~/f1tenth_gym/gym/f110_gym/envs/dynamic_models.py` 는 하드웨어 팀 모터 모델로 수정됨 (10/29, 커밋 안 됨).
  | 항목 | gym 원본 | 수정본 |
  |---|---|---|
  | 질량 m | 3.74 kg | 5.00 kg (회전관성 I 0.04712 는 그대로) |
  | a_max | 9.51 m/s² | 14.2 (K_T 0.002281 × 120 A × 13 / (5 × 0.05)) |
  | v_max / v_min | 20 / −5 m/s | ±14.8 (11.1 V / K_E 0.00289 / 13 × 0.05) |
  | 저속 모델 조건 | \|v\| < 0.5 | v < 0.5 (후진만 다름) |
  - 이 모델 + 물리 step 0.01 s 에서는 누락 없이도 w1.0 0/5 (11/22 커밋도 같음 → 코드 탓 아님). 상자3 앞 0.506 m/s·조향 8° 에서 요레이트 13 → 542 °/s 로 0.15 s 만에 발산
  - 원인 분리 (w1.0, 누락 없음): 가속·속도 한계만 수정 2/2, **질량만 5 kg 0/2**. ST 모델 요 방정식 강성 ≈ μ·m/(v·I·l)·(…) — 0.5 m/s 에서 m 3.74: 227 /s, m 5: 303 /s, RK4 안정 한계 ≈ 2.78/dt = 278 /s → 0.50~0.55 m/s 에서 발산
  - 해결: `eval_gap_follow.py --dt` 추가, 기본 0.005 s. 수정 모델에서 누락 없음 w1.0 5/5 96.3 s 4.0 cm, w1.2 5/5 (`results/exp1127/mod_dt005.csv`)
  - 하드웨어 팀에 전달: I 를 질량에 맞춰 올리거나(0.04712 × 5/3.74 = 0.063) step 0.005. K_T 0.002281 은 Proposal 30장 이론값 0.00251·JMAG 0.00277 과 다름
- **hole_mode 비교** (수정 모델, dt 0.005, gap_safe, 3바퀴 × 5, `results/exp1127/d5_*.csv`). 값 = 완주, 괄호 = 상자1/2/3 최소 여유 cm
  | 누락 | hole_mode | w1.0 | w1.2 |
  |---|---|---|---|
  | 없음 | none | 5/5 (최소 4.0) | 5/5 (최소 8.0) |
  | edge 평균 8점 | none / bridge / bridge_fill | 0/5 / **5/5 (4.0/6.0/7.2)** / 5/5 (4.0/6.0/7.2) | 0/5 / 5/5 (8.0/10.0/11.7) / 5/5 |
  | edge 평균 16점 (8~24) | none / bridge / bridge_fill | 0/5 / **5/5 (4.0/6.0/7.2)** / 5/5 (6.0/6.0/6.3) | 0/5 / 5/5 (6.3/10.0/10.8) / 5/5 (10.0/10.0/11.7) |
  | burst 30 % | none / bridge | 0/5 / 0/5 | 0/5 / 1/5 |
  - w0.8 은 누락 없이도 0/5 (틈 − 차폭 0.17 m) 라 제외. gym 원본·dt 0.01 에서도 edge 결과는 같은 경향 (edge8 w1.0 none 0/5 → bridge 5/5)
- **실차 bag 재생** (11/25 정지 덕트, gap_safe, 조향 중앙값): d060 −1.6° → bridge −2.7°, d080 −1.6° → −3.2° (단 틈 있음 101/147, 46 스캔 틈 없음),
  d100 −1.6° → −1.8°, d120 −1.6° → −2.1°. bridge_fill 은 bridge 와 같음
- **바꾼 것:**
  | 항목 | 이전 | 이후 | 이유 |
  |---|---|---|---|
  | `hole_mode` (params.yaml·gap_safe) | none | bridge | 모서리 누락 none 0/5 → 5/5, 누락 없을 때 여유 그대로. bridge_fill 은 모르는 구멍을 빈 공간으로 보므로 제외 |
  | `hole_mode` (gap_fast) | (params 따름) | none 명시 | fast 는 미검증 |
  | 시뮬 물리 step | 0.01 s 고정 | `--dt` 기본 0.005 | 하드웨어 팀 모델 발산 |
- 확인 (저장소 기본값, `--set` 없음, w1.0 × 3): 누락 없음 3/3 99.4 s 최소 5.7 cm, edge16 3/3 96.3 s 4.0 cm (`final_safe_*.csv`)
- 남은 것: burst 30 % (벽 전체 흩어진 누락) 미해결. d080 bag 에서 틈이 사라지는 스캔 46개. 실차 주행 bag 으로 재확인

### 실측 누락 패턴을 시뮬에 반영 — 2026-11-27 (Proposal 16장 2번)
- 도구 `sim_tools/corner_holes.py`: 유효 점만 이었을 때 |Δr| > 0.3 m 면 모서리, 그 사이 무효 점 수 = 모서리 구멍 길이. 나머지 구멍 = 벽면 구멍
- 실측 (11/25 정지 덕트 bag 7개, 1,001 스캔, ±120°, `results/exp1127/corner_holes_duct.csv`):
  | 항목 | 값 |
  |---|---|
  | 모서리 구멍 확률 | 1.0 (bag 별 0.997~1.0) |
  | 모서리 구멍 길이 | 평균 13.1·중앙 14·90 % 23·최대 27 점 (TEA) = 시뮬 점 평균 12.4·90 % 21.9 |
  | 벽면 구멍 | 점 비율 0.146, 평균 1.5 점 (스캔당 약 96개) |
  - 상자 좌·우·정지 bag 의 긴 구멍(최대 187점)은 범위 안에 벽이 없는 열린 방향이라 제외
- eval 옵션 `--bg-dropout`/`--bg-burst`: 벽면 짧은 구멍(burst)을 edge 누락과 겹침. 결과 csv 에 dt·dropout_burst·bg_dropout 열 추가
- 결과 (수정 모델, dt 0.005, gap_safe, 3바퀴 × 5, `results/exp1127/real_*.csv`). 값 = 완주, 괄호 = 상자1/2/3 최소 여유 cm
  | 누락 | none | bridge |
  |---|---|---|
  | 벽면 15 %만 | — | w1.0 5/5 (4.0/5.7/5.7), w1.2 5/5 (8.0/8.0/10.0) |
  | edge 13 + 벽면 15 % | w1.0 0/5, w1.2 0/5 (첫 상자 근처 충돌) | w1.0 5/5 (4.0/4.0/4.5), w1.2 5/5 (8.0/8.0/10.0) |
  | edge 16 + 벽면 15 % | w1.0 0/5, w1.2 0/5 | w1.0 5/5 (4.0/4.0/5.7), w1.2 5/5 (6.0/8.0/8.2) |
- 판단: Proposal 16장 2번(실측 누락 반영 재평가) 완료. w1.0 최소 여유 4 cm (맵 2 cm 단위) 는 넉넉하지 않음
- 다음: 16장 1번 남은 것 — d080 bag 에서 bridge 후 틈 없는 스캔 46/147 원인

### max_bridge 20 → 30 — 2026-11-27 (Proposal 16장 1번: 실측 스캔에서 틈이 올바르게 잡히는지)
- 문제: d080 bag 에서 bridge 후에도 46/147 스캔 틈 없음
- 원인: 오른쪽 벽(1.9 m) → 먼 벽(3.6 m) 모서리(−16°~−12°) 구멍이 21~22점이면 max_bridge 20 초과 → NaN 이 남아 틈이 −30.7~−15.5°(0.27 m)·−10.0~+6.7°(0.30 m)로 갈림
  → 둘 다 min_gap_width 0.31 미만. 구멍 17점인 스캔은 −30.7~−5.2°(0.45 m) 로 정상
- 실측 모서리 구멍 90 % 23·최대 27점 (corner_holes_duct.csv) → 30 으로 올림 (TEA 약 7°, 1 m 에서 약 12 cm 를 건너 비교)
- 실차 bag 재생 (gap_safe 기본값):
  | bag | 틈 있는 스캔 20 → 30 | 조향 20 → 30 |
  |---|---|---|
  | d060 | 141/141 → 141/141 | −2.7° → −6.3° |
  | d080 | 101/147 → 147/147 | −3.2° → −4.7° |
  | d100 · d120 | 100 % | −1.8° · −2.1° (같음) |
  | d150 · d200 | 100 % | +1.9° → −2.1° · −1.4° → −2.1° |
- 시뮬 (수정 모델, dt 0.005, 3바퀴 × 5, `results/exp1127/mb*.csv`, 상자1/2/3 최소 여유 cm):
  | 누락 | max_bridge 20 | 30 |
  |---|---|---|
  | 없음 | w1.0 5/5 (4.0/6.0/7.2) | w1.0 5/5 (4.0/6.0/7.2), w1.2 5/5 (8.0/10.0/11.7) |
  | edge 13 + 벽면 15 % | w1.0 5/5 (4.0/4.0/4.5) | w1.0 5/5 (4.0/6.0/5.7), w1.2 5/5 (8.0/10.0/10.0) |
  | edge 16 + 벽면 15 % | w1.0 5/5 (4.0/4.0/5.7) | w1.0 5/5 (4.0/4.5/5.7), w1.2 5/5 (8.0/8.0/10.0) |
  | edge 20 + 벽면 15 % | w1.0 5/5, w1.2 5/5 (4.5/6.3/10.0) | w1.0 5/5 (4.0/4.5/5.7), w1.2 5/5 (7.2/8.0/10.0) |
- 판단: 16장 1번 해결 (정지 bag 기준). 남은 것: d100·d120 조향 −2° — 1.0 m 넘는 장애물이 fixed gap_threshold 틈에 포함 (알려진 한계), 주행 bag 으로 확인

### 실측 차 길이로 시뮬 재확인 — 2026-11-28 (브랜치 lidar/integrate-launch)
- 조원 `lidar/field-notes-2026-11-25` 병합 (aec0f10): `vehicle` car_front 0.446 → 0.400, car_rear 0.122 → 0.135 (11/25 줄자), `stop_without_gap`(기본 false)
- 재평가 (수정 모델, dt 0.005, gap_safe 기본값, 3바퀴 × 5, `results/exp1128/len_*.csv`). 값 = 완주, 괄호 = 상자1/2/3 최소 여유 cm
  | 누락 | w1.0 | w1.2 |
  |---|---|---|
  | 없음 | 5/5 (4.0/6.0/7.2) | 5/5 (8.0/10.0/11.7) |
  | edge 13 + 벽면 15 % | 5/5 (4.0/6.0/5.7) | 5/5 (8.0/10.0/10.0) |
  | edge 20 + 벽면 15 % | 5/5 (4.0/4.5/5.7) | 5/5 (7.2/8.0/10.0) |
- 판단: 0.446 일 때(mb30_*)와 같음. 최소 여유는 상자 옆(측면)에서 나와서 앞 길이 4.6 cm 차이는 영향 없음. 파라미터 변경 없음
- ROS 경로(rviz) 참고: f1tenth_gym_ros 브리지는 물리 step 0.01 고정이라 수정 모델에서 0.51 m/s 에 요레이트 −500 °/s 로 발산 (상자3 앞 정지).
  브리지를 step 0.005 × 2 로 감싸면 LiDAR 구간 통과, 차체 최소 여유 1.9 cm (s 13.7, 상자1 앞, 250 Hz 제어라 평가값 4 cm 와 다름). 래퍼는 저장소 밖
- 다음: Jetson 의 첫 주행 bag(`lidar_single_obstacle_20261125_164231`, `lidar_single_full_block_20261125_165815`)을 노트북으로 복사해 현재 설정(bridge·max_bridge 30)으로 재생

### 조향 한계 좌우 비대칭 시뮬 — 2026-11-28 (브랜치 lidar/integrate-launch)
- 13.2°/19.8° 출처: 11/25 노트북 계산값 (Jetson `manual_drive/steering_trim.json` trim −0.10 → 서보 중립 0.4304 가정). 실측 아님.
  같은 날 조원 현장 기록(`lidar_field_report_2026-11-25.md`): 중립 0.4419 로 다시 맞춤, 게인 −1.2135, 서보 0.15–0.85,
  받침대 영상 추정 바퀴 각 왼쪽 약 20–23°·오른쪽 약 22–26° → 13.2/19.8 은 옛 중립 기준, 최악 가정으로만 씀
- 추가: `eval_gap_follow.py --plant-steer LEFT RIGHT` [deg] = 시뮬 차의 실제 바퀴 한계 (명령은 그대로, 차에서만 자름). csv `plant_steer` 열
- 결과 (수정 모델, dt 0.005, gap_safe, 3바퀴 × 5, `results/exp1128/ps*.csv`). 값 = 완주, 괄호 = 상자1/2/3 최소 여유 cm
  | 바퀴 한계 (왼/오) | 누락 | w1.0 | w1.2 |
  |---|---|---|---|
  | 13.2 / 19.8 | 없음 | 5/5 (4.0/6.0/7.2) | 5/5 (8.0/10.0/11.7) |
  | 13.2 / 19.8 | edge 13 + 벽면 15 % | 5/5 (4.0/6.0/6.0) | 5/5 (8.0/8.2/10.0) |
  | 20 / 22 | 없음 | 5/5 (4.0/6.0/7.2) | 5/5 (8.0/10.0/11.7) |
  | 20 / 22 | edge 13 + 벽면 15 % | 5/5 (4.0/6.0/5.7) | 5/5 (8.0/10.0/10.0) |
  - 확인: 5°/5° 면 카메라 구간 커브(s 9.0)에서 이탈 → 자르기는 동작함. 13.2/19.8 궤적(w1.0 1바퀴): LiDAR 구간 조향이 왼쪽 13.2° 에 걸린 시간 4.9 %, 오른쪽은 최대 −6.4° 로 안 걸림 (트랙이 왼쪽으로 돎)
- 판단: 왼쪽 13.2° 까지 줄어도 시뮬 결과 같음. 단 명령 각도 → 실제 바퀴 각 비율(게인)이 틀리면 생기는 과조향은 이 시험에 없음 (영상 추정: 명령 한계 ~14° 에 바퀴 20°+)

### 과조향 비율(명령 → 실제 바퀴 각) 시뮬 — 2026-11-28 (브랜치 lidar/integrate-launch)
- 근거 (조원 11/25 기록): 중립 0.4419·게인 −1.2135·서보 0.15–0.85 → 서보 끝 명령 각 왼 13.8°·오른 19.3°, 영상 추정 바퀴 각 왼 20–23°·오른 22–26°
  → 비율 왼 1.45–1.67·오른 1.14–1.35 (영상 추정이라 불확실)
- 추가: `eval_gap_follow.py --steer-gain LEFT RIGHT` (실제 바퀴 = 명령 × 비율, 그다음 `--plant-steer` 로 자름). csv `steer_gain` 열
  - 처음 구현은 step 마다 비율이 거듭 곱해지는 버그(명령 사이 10 step → 1.05 가 약 1.6) → 고친 뒤 결과만 남김
- 결과 (수정 모델, dt 0.005, gap_safe, 3바퀴, `results/exp1128/sg_*.csv` 는 ×5, 나머지 ×3 은 커밋 안 함). 괄호 = 상자3 최소 여유 cm
  | 비율 왼/오 (바퀴 한계) | w1.0 | w1.2 |
  |---|---|---|
  | 1.0 / 1.0 (기존) | 5/5 (7.2) | 5/5 (11.7) |
  | 1.1 / 1.1 | 3/3 (4.5) | 3/3 (8.9) |
  | 1.2 / 1.0 · 1.2 / 1.2 | 3/3 (2.8 · 2.0) | 3/3 (7.2) |
  | 1.0 / 1.3 | 3/3 (7.2) | 3/3 (10.8) |
  | 1.3 / 1.3 | 0/3 (상자3 s 23.0) | 3/3 (5.7) |
  | 1.45 / 1.0 | 0/3 (상자3 s 22.4) | 3/3 (2.8) |
  | **1.45 / 1.14 (20/22)** 누락 없음 · edge13+벽면15 % | **0/5 · 0/5** (상자3 s 22.2–22.5) | 5/5 (2.8) · 5/5 (2.0) |
  | **1.67 / 1.35 (23/26)** 누락 없음 · edge13+벽면15 % | **0/5 · 0/5** | 0/5 · 0/5 (상자3 s 23.1–23.3) |
  | 0.8 / 0.8 (덜 꺾임) | 3/3 (상자1 2.0) | 3/3 |
- 해석: 왼쪽 비율만 문제. 트랙이 왼쪽으로 돌고 상자3이 안쪽이라 왼쪽으로 더 꺾이면 안쪽 상자3으로 파고듦. w1.0 허용 ≈ 왼 1.2 (상자3 여유 2.8 cm)
- 판단: 영상 추정대로면 실차 w1.0 은 상자3 충돌. **실차 전 할 일: 받침대에서 명령 ±5·±10·±15° 에 바퀴 각 실측 → 비율 확인**.
  1.2 넘으면 VESC `steering_angle_to_servo_gain` 보정(차량 설정) 또는 노드에서 좌우 비율로 나눠 보정 (아직 안 함, 결정 필요)

### 12/3 실차 코너(정면 벽 파인 곳) 시뮬 맵·차 모델·use_front_block — 2026-12-03 (브랜치 lidar/integrate-launch)
- 배경: 덕트 안 왼쪽 90° 코너, 바깥(정면) 벽 S자 굴곡. fixed gap_threshold 1.0 이라 1 m 너머 정면 벽이 틈에 들어가 center 목표가
  정면에 머묾 → 정면 0.95 m 에서야 목표 60° → 0.6 m/s 두 번 충돌(오른쪽 앞), 0.3·0.5 도 스침. gap_threshold 1.5/2.0 은 w1.0·w1.2 완주 깨짐(g15/g20_v06)
- **맵** `track_c1203` (기존 맵 그대로): `sim_tools/bag_track_profile.py` 로 notch_v06_run2 /scan → 중심선 + 좌우 벽 거리
  (`sim_tools/data/car1203_notch.csv`) → `make_track_maps.py --measured ... --marks box:9.3 corner:12.3`.
  LiDAR 구간 = 실측 통로 14.2 m 그대로, 카메라 구간 = 합성 U턴(벽 없음). `track.py` PolyTrack (Track 과 같은 인터페이스)
  - /odom 은 이 bag 들에서 속도 부호·yaw 가 반대라 안 씀 → 스캔 ICP 로 위치. v0.5 bag 으로 뽑아도 코너 파임 1.13 m·상자 0.37 m 같음
  - 치수: 들어가는 통로 1.3~1.5 m, 코너 바깥 벽 중심선에서 최대 1.30 m(s 11.8), 출구 1.0~1.2 m, 오른쪽 상자(s 9.3) 벽에서 약 0.5 m
  - 확인: 실차 위치마다 맵으로 만든 시뮬 스캔 → compute_drive 목표 각도가 실측 스캔과 ±1° 안 (실측 재계산 = /gap/target 로그와 같음)
  - 그림: `docs/figures/track_c1203_vs_bag.png`, `track_c1203_preview.png`, `car1203_notch_profile.png`
- **재현** (gap_safe, max_speed 0.6, --dropout 1.0 edge 13, 3바퀴 × 5, `results/exp1203/`)
  - 이상적 차(기존 평가와 같음): 5/5, 코너 최소 여유 14~18 cm → 재현 안 됨. 실차는 같은 곳을 15~20 cm 더 바깥으로 달리고 늦게 꺾음
  - bag 5개 전부(0.3·0.5·0.6) ICP 궤적 ↔ /drive 명령으로 맞춤: **실제 속도 = 명령 × 1.30** (0.6 → 0.78 m/s),
    **바퀴 각 = 1.23 × 명령 − 5.2°**, 왼쪽 최대 17.1°, 지연 0.1 s. (bag 별 비율 1.13~1.17·오프셋 −4.7~−5.0°, 속도비 1.29~1.32 로 일정)
    → eval 에 `--steer-bias`, `--speed-gain` 추가
  - 실차 모델 (`--steer-gain 1.23 1.23 --steer-bias -5.2 --plant-steer 17.1 24 --delay 0.1 --speed-gain 1.30`):
    0.6·0.5·0.3 모두 0/5, **코너 s 12.1~12.2 충돌** (실차 0.6 충돌 위치, 실차 bag 5개 모두 이 코너에서 오른쪽 여유 0) → 재현
  - 중간 확인: 오프셋만(-4.8) → 헤어핀 s 5.2 충돌 / 비율 1.17 만 → 16~22 cm / 1.17·−4.8·지연 0.1 (속도비 없음) → 5/5, 코너 8~10 cm
- **core.py `use_front_block`** (기본 false, params.yaml 에 키만 추가, gap_safe.yaml 그대로):
  정면 거리(±5° 중간값) < front_block_dist(1.5) 이고 정면 ±15° 점에 맞춘 벽 기울기 ≤ 25° 일 때만,
  정면 ±30° 안 거리 < 정면+0.5 인 점을 틈 찾기에서 뺌 (목표 거리·틈 없을 때 처리는 그대로)
  - 기울기 조건 없이(거리만) 켜면: 이상적 차 w1.0·w1.2 **0/5** (상자3, 반원 커브 바깥 벽이 정면 1.1~1.2 m 로 계속 보여 커브 내내 켜짐 →
    목표 +11° 안쪽). dist 1.2·±20° 로 좁혀도 0/5. 입사각: 실차 코너 정면 벽 −3~7°, 시뮬 반원 커브 48~75° → 기울기 조건 추가
  - 결과 (값 = 완주, 괄호 = 최소 여유·위치)
    | 차 모델 | 속도 | 토글 | c1203 | w1.0_b0.4 | w1.2_b0.4 |
    |---|---|---|---|---|---|
    | 이상적 | 0.6 | off | 5/5 (14 cm, 코너) | 5/5 (4.0) | 5/5 (8.0) |
    | 이상적 | 0.6 | on | 5/5 (6 cm, 코너 안쪽) | 5/5 (4.0, off 와 같음) | 5/5 (8.0, off 와 같음) |
    | 실차 | 0.6 | off → on | 0/5 → **4/5** (1회 코너 충돌) | 0/5 → 0/5 (상자1 s 13.6) | 0/5 → 0/5 (상자1 s 14.3) |
    | 실차 | 0.5 | off → on | 0/5 → **5/5** (4.5 cm) | 0/5 → 0/5 (상자1) | 0/5 → 0/5 (상자1) |
    | 실차 | 0.3 | off → on | 0/5 → **5/5** (코너 16 cm, 헤어핀 2 cm) | 0/5 → 0/5 (상자1) | 0/5 → 0/5 (상자1) |
- 판단
  - 토글은 이 코너를 고치고(실차 모델 0/5 → 4~5/5) 기존 맵(이상적 차)엔 영향 없음. 단 여유가 2~8 cm 로 작음. 기본값 off 유지
  - **더 큰 문제는 차 보정**: 실차 모델로는 기존 w1.0·w1.2 도 토글과 상관없이 상자1(오른쪽 벽 상자)에서 0/5. 원인은 조향 오프셋 −5° (오른쪽)
    → 실차 전 할 일: 서보 중립(trim) 다시 맞추기, 속도 게인(명령 0.6 → 실제 0.78) 확인. 받침대에서 명령 0° 바퀴 각·직선 주행 쏠림 측정

### 12/3 저녁 ~ 12/4 실차 결과 · 파라미터 반영 — 2026-12-04 (브랜치 lidar/integrate-launch)
**12/3 저녁**
- 조향 중립: f1tenth_ws `vesc.yaml` `steering_angle_to_servo_offset` 0.5304 → **0.4419** (받침대에서 0° 직진 확인, 원본 `vesc.yaml.bak_1203`).
  팀 레포 밖(f1tenth_ws)이라 여기에만 기록
- 박스 있음 + `use_front_block` on 실차:
  - min_speed 0.5: max_speed 0.5·0.6 모두 박스 충돌
  - min_speed 0.3: 0.6 통과 (코너 여유 2~3 cm), 0.7 통과 (여유 0~5 cm), 0.8 왼쪽 파인 코너 충돌 2회
- 0.8 충돌 분석: 진입 시 토글이 켜졌다 꺼졌다 하며 조향 18° → 1° → 18° 출렁임, 이후 조향 21~22° 명령에도 못 돎
- 원인 가설: 왼쪽 조향이 `servo_min` 0.15 에서 잘림 (왼쪽 약 14°, 오른쪽 약 19°)

**12/4**
- `servo_min` 0.15 → **0.03** (0.12 → 0.09 → 0.06 → 0.03 단계별, 소리·떨림·간섭 없음, 왼쪽이 오른쪽보다 약간 덜 꺾임).
  이것도 f1tenth_ws `vesc.yaml` 이라 여기에만 기록
- 주의: team1_ws 를 source 한 셸에서 f1tenth_ws 를 빌드하면 `f1tenth_ws/install/setup.sh` 에 team1_ws 가 들어가
  gap_follow 가 수업 패키지로 잡힘 → **f1tenth_ws 빌드는 `env -i` 깨끗한 셸에서**
- 라이다 드라이버가 Checksum error 후 'read past end of buffer' 로 죽거나 Operation timed out 반복.
  배터리 부족 의심 (12/3 젯슨 갑자기 꺼짐 포함). 새 네트워크 주소 192.168.50.2 도 12/4 처음 보임. 미해결
- 0.8 재시험은 배터리 문제로 못 함

**파라미터 반영 (12/4)**
- `params.yaml`·`gap_safe.yaml` gap_follow: `min_speed` 0.5 → **0.3**, `use_front_block` false → **true**
- `deadman_gate.max_speed` 기본값 0.5 → **0.6** (실차 통과 최고 속도; params.yaml + 노드 기본값)
- core.py 기본값(`GapFollowConfig`)은 그대로. 단위 테스트 86 passed

**다음 할 일**
- ydlidar 노드 `respawn=True`, `respawn_delay=2.0` 추가 검토
- `use_front_block` 히스테리시스 (켜지면 잠깐 유지) — 0.8 진입 시 출렁임 대응
- `servo_min` 0.03 으로 0.8 재시험

### 12/4 오후 실차 결과 · 파라미터 반영 — 2026-12-04 (브랜치 lidar/integrate-launch)
**라이다·전원**
- `lidar_tea.yaml` `intensity_bit: 16` 추가로 시작 시 Checksum error 후 드라이버가 죽던 문제 해결 (커밋 f074bb4)
- 배터리 방전으로 젯슨 꺼짐 1회, 교체 후 정상. 오늘 라이다 timeout·Checksum error 도 배터리 영향 의심

**실차 결과** (min_speed 0.3, `use_front_block` on, servo_min 0.03)
- 0.8, gap 1.0: 기존 배치·반대 방향·박스 위치 변경 모두 통과 → 12/3 0.8 충돌 원인은 왼쪽 조향 제한(servo_min 0.15)으로 확인
- 직선 흔들림: `max_steer_rate_deg` 360 → 180 으로 줄어듦. 240 은 흔들림·박스 여유 모두 180 보다 나쁨
- 박스를 살짝 옮긴 배치에서 gap 1.0 은 rate 180·240·360 모두 충돌 → 원인은 늦은 인지
  (명령 0.8 은 실제 약 1 m/s 라 gap 1 m 기준이면 1초 안에 피해야 함)
- gap_threshold 1.3, rate 180, 0.8: 그 배치(아슬아슬), 왼쪽 코너(박스 오른쪽), 반대 방향, 직선 지그재그, 박스 없음 모두 통과
- 박스 없음에서도 중간중간 움찔 (감속 0.8 → 0.3 또는 토글 출렁임 의심, bag 분석 예정)
- 12/3 시뮬에서 gap 1.5·2.0 이 기존 맵을 깼던 건 보정 전 조건이라, 시뮬로 gap 1.3 재확인 필요

**파라미터 반영**
- `params.yaml`·`gap_safe.yaml` gap_follow: `gap_threshold` 1.0 → **1.3**, `max_steer_rate_deg` 360.0 → **180.0**
- `deadman_gate.max_speed` 0.6 → **0.8** (params.yaml, deadman_gate.py 기본값, 런치 파일 주석)
- core.py 기본값(`GapFollowConfig`)은 그대로. 단위 테스트 86 passed

**다음 할 일**
- 시뮬로 gap_threshold 1.0 vs 1.3 비교 (보정 후 차 모델)
- 움찔 원인 분석 (g13_r180_nobox bag)
- 토글(`use_front_block`) 히스테리시스, ydlidar respawn 검토

### 코너 진입 제어기 별도 브랜치 통합 — 2026-12-04 (codex/lidar-corner-entry-18)

- 사용자 요청: 최신 `lidar/integrate-launch`의 9f1e462 기준으로 이 채팅의 코너 제어기만 통합해 새 브랜치에 게시. Jetson 배포는 하지 않음.
- 정면 벽·출구 확인 → 바깥쪽 준비 → 지연을 고려한 조기 회전 → 라이다 출구 정렬 시 조향 해제. ROS·시뮬이 같은 `DriveController` 사용. 다른 채팅의 trajectory_guard는 제외.
- `params.yaml`·safe·fast의 조향 한계 18°, `use_corner_entry: true`, 별도 `corner_entry_speed: 0.35`. 기존 속도 계산의 `corner_speed: 1.0`과 분리. 최신 gap 1.3·rate 180·deadman 0.8은 유지. fast는 기존 실차 사용 금지 경고 유지, 주행 검증 제외.
- Ubuntu VM에서 낮은 우선순위·수치 스레드 1개·한 작업씩 검증. 146 tests passed, gap_follow 빌드 및 localhost ROS 노드 합성 스캔 시험 성공.
- 폭 0.8~1.2 m 좌우 단독 코너 일반 24/24·노이즈/누락/지연/속도 오차 24/24 통과. 각 묶음의 0.8 m 사례는 6/6 통과, 물리 조향 한계 ±18° 유지.
- 전체 코스 각 2회·3바퀴: 실측 c1203 2/2, 폭 1.2 m 2/2. 폭 1.0 m 상자 코스는 코너 제어 on/off 모두 0/2로 실패가 남음. 실차 검증 결과가 아님.
- 상세 조건·한계: `docs/corner_entry_integration.md`, 요약 CSV: `sim_tools/results/corner_entry_20261204/`.

## 2026-12-04 — 개야무짐 저장 설정 업로드

사용자 요청으로 Jetson의 `1204_2305_개야무짐.json`·`.yaml` 원본을 `team1_bringup/config/`에 보관했다. 원본 바이트·해시를 비교했으며 기본 설정과 실행 코드는 변경하지 않았다. 설정 범위와 별도 코너 속도는 `1204_2305_개야무짐/docs/1204_2305_개야무짐_설정.md` 참조.


## 2026-12-04 — 1204_2305_개야무짐 주행 코드 보관

사용자 요청으로 23:22 개선 전 백업의 원본 계산부·ROS 노드·튜닝 UI·전체 설정·실행 구성을 `1204_2305_개야무짐/`에 추가했다. 당시 설치 코드와 소스 해시 일치 확인. 이후 개선본과 구분하며 실행 보조 파일 출처는 SOURCE_MANIFEST.json에 기록한다. 실제 차량 실행은 하지 않았다.


## 2026-12-04 — 주행본 폴더 통합

사용자 요청으로 주행본을 최상위 `1204_2305_개야무짐/`으로 이동했다. 설정 설명도 폴더 안으로 이동하고, 외부에 중복된 JSON·YAML은 내부 원본과 바이트 일치 확인 후 제거했다. 소스·실행 설정 원본 해시는 그대로이며 내부 상대 경로를 유지했다. 빌드 안내에 `--base-paths src`를 명시했다.


## 2026-12-05 — lidar/Seongjae 주행본 구분

- 사용자 요청으로 번호 대신 `기존_통합/`, `1204_2305_개야무짐/`, `최신_수정본/`으로 구분했다.
- `기존_통합`은 브랜치 루트 패키지를 소스·설정 그대로 복사한 독립 빌드용 스냅샷이다. 루트 패키지는 기존 경로 호환을 위해 유지했다.
- `1204_2305_개야무짐`의 주행 코드·설정·출처 기록은 변경하지 않았다.
- `최신_수정본`은 맥 AGY 작업본의 틈 안정화/반전 억제/직진 기억 해제/고급 UI를 별도 보관한다. 실행용 원본의 보조 스크립트를 함께 두고, 이 복사본의 빌드 스크립트만 gap_follow와 lidar_tuning을 명시적으로 빌드하게 했다.
- 설정: 기준 주행본과 같은 속도·조향값을 유지하고 최신 안정화 파라미터만 해당 버전 YAML에 포함했다. 원본/V1/V2의 고정 스캔 비교 결과를 evidence에 보관한다.
- 세 폴더에 COLCON_IGNORE를 두어 루트 colcon 탐색에서 중복 패키지를 제외했다.
- 이번 정리는 GitHub 소스/문서 작업이다. Jetson 배포, 장치 실행, VESC 내부 설정 변경은 하지 않았다.

정리 검증: 기존 통합의 순수 로직 141개, 보존 주행본 101개, 최신 수정본 136개 통과. 기존 통합의 PyYAML 의존 설정 테스트는 맥에 해당 의존성이 없어 실행하지 않았다. 설치·실차 빌드/주행은 하지 않았으며 출처 해시로 원본 보존을 확인했다. 상세: `docs/driving_organization_validation.json`.


## 2026-12-05: battery display in tuning UI

- Added voltage and approximate 3S/5250mAh charge display to the latest snapshot and the existing Jetson UI package.
- Live source: /sensors/core; stopped runtime: explicit read-only COMM_GET_VALUES request. Battery reads are serialized with UI runtime start/stop, and rejected during hardware use.
- Percent is a clamped linear voltage index between10.5V (display endpoint only) and12.7V (user-confirmed full VESC reading). No VESC cutoff/control settings were changed.
- Stale ROS samples expire after2s; explicit idle reads expire after30s. The UI hides the current estimate when stale.
- Latest snapshot:151 Python tests and JavaScript controls test passed. Existing Jetson UI package built; idle API and actual page button were verified. Vehicle runtime was not started by this task. Latest driving algorithm was not deployed by this battery-only change.

### 카메라 + 라이다 통합 — 2026-12-05 (브랜치 `camera/namryeol`, 폴더 `1205_통합주행/`)
- **목표:** 카메라 차선 주행기(12/3 실차 검증)와 `1205_1710_카메라통합용_original` 라이다 주행기를 이어서 한 바퀴. 라이다 원본 폴더는 고치지 않음
- **구조:** 카메라 → `/drive_vision`, gap_follow → `/drive_lidar` (`lidar/lidar_drive.yaml` = corner_drive.yaml 사본, 출력 토픽만 다름),
  `switch/mode_manager_node.py`(팀 mode_manager 사본 + 아래 규칙) → `/drive_auto` → 원본 trial_deadman_gate(RB) → mux(LB 우선) → VESC.
  하드웨어 launch 는 원본 `manual_launch.py` 그대로, `ROS_DOMAIN_ID=93`. 실행 `bash 1205_통합주행/run_integrated.sh [mode:=auto|vision|lidar]`
- **바퀴 띄운 시험 (데드맨 상한 1.0):** RB 안 누름 → 0, LIDAR 수동 전환 → 1.00 (라이다 명령 3.8~3.9 가 상한에 잘림), RB 뗌 → 즉시 0, LB+스틱 → 사람 조종 우선
- **바꾼 것 (모두 실차 주행 기록으로 원인 확인 후)**
  | 항목 | 이전 | 이후 | 이유 |
  |---|---|---|---|
  | 덕트 입구 전환 | 양쪽 벽 0.8 m 5스캔 | + 카메라 테이프 놓침 & 양쪽 벽 1.0 m (`lane_lost_needs_both`) | 테이프 끝은 깔때기 밖(왼 0.50 / 오 4.5 m). 한쪽 벽에서 넘기자 gap_follow 가 트인 바깥으로 −20° → 충돌 |
  | 테이프 끝 | 정지 | 0.5 m/s 직진 최대 1.5 m (`lost_crawl_*`: 2 s 이상 따라오다, 조향 ±0.12 rad 안에서 놓쳤을 때만) | 통로 안까지 들어가야 라이다 |
  | 덕트 안 복귀 | 벽 없음 10스캔 → VISION | 끔 (`allow_return: false`) | 덕트 폭 1.6 m 라 벽 0.80~0.95 m 가 기준 근처 → 덕트 안에서 카메라로 돌아가 정지 |
  | 덕트 출구 | — | EXIT: 좌우 둘 다 1.1 m 밖 또는 한쪽 2.5 m 밖 2스캔 → 0.5 m/s 직진(최대 2.5 m) | 출구에서 gap_follow 가 트인 쪽으로 −17° 꺾어 테이프 밖. 덕트 안 1891 스캔 중 한쪽 > 2.0 m 는 출구뿐 |
  | 출구 → 카메라 | — | 카메라 `ok_both` 또는 `ok_right` 0.2 s (`exit_accept`), 넘긴 뒤 3 s 0.5 m/s, 놓치면 다시 EXIT | 출구 뒤 1.5 m 직선 + 왼쪽 90°. 안쪽 테이프는 시야 밖이라 바깥(오른쪽) 테이프만 보임 |
  | 카메라 어두운 바닥 | V ≥ 120 | 못 찾았을 때만 V ≥ 60 재시도 (`dark_v_min`) | 출구 쪽 테이프 V ≈ 80, 바닥 29. 밝은 바닥 결과는 그대로 (12/3 사진 41장) |
  | 카메라 속도 | 1.8 / 0.9 | 1.0 / 0.7 (통합 첫 시험) | 이 세트의 VESC 설정에서 다시 올릴 예정 |
- **결과:** 1.0 m/s 상한, 테이프에서 출발 → **연속 3바퀴** (약 22 s/바퀴, 80 s 동안 RB 유지, 정지·이탈 없음). 그 전 시험 13회는 위 표의 문제로 실패/수정
- **실수·주의:** Mac 에 브리지가 여러 개 떠서 통합 실행이 3개 동시에 뜸 (VESC 드라이버 3개) → `run_integrated.sh` 에 flock. 원본 폴더 `validation/` 이 git 에 없어 LB 가드가 죽음 → 실행 스크립트에서 생성
- **다음:** 속도 올리기 (카메라 1.8/0.9, 데드맨 상한 4.0 — 라이다 검증값), 출구 코너 다시 확인. 출구 처리는 이 트랙 모양(출구 뒤 왼쪽 90°)에 맞춘 값
