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
