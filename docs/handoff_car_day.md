# 실차 테스트 인계 (실차 테스트 2026-11-25, 노트북 Claude Code 용)

이 문서를 먼저 읽고, 진행 절차는 `docs/car_day_checklist.md`(①~⑦)를 따른다. 규칙은 `CLAUDE.md` 그대로 적용된다
(main 에서 작업, 작업 단위 커밋, 파라미터를 바꾸면 `docs/session_log.md` 에 기록, 시스템 패키지 변경 전 사람에게 확인).

## 11/25 현장 요약

단계 번호는 이 절 기준, 괄호 안 ①~⑦ 은 `car_day_checklist.md`. 접속·복사 명령은 `laptop_ssh_workflow.md`.

**순서 (오전 2시간 목표: 0~4 가 70분, 남은 50분에 5·6)**

| 단계 | 시간 | 체크리스트 |
|---|---|---|
| 0 접속 | 10분 | — |
| 1 Jetson 준비 | 15분 | 0 |
| 2 비상정지 시험 (바퀴 띄움) | 20분 | ① |
| 3 LiDAR | 10분 | ② |
| 4 bag + 누락 패턴 | 15분 | ③ (`e0_room_static` 있으면 그것부터) |
| 5 실측 | 남은 시간 | ④⑤ + 아래 추가 |
| 6 정지 인식 → 속도 → 0.5 m/s 주행 | 남은 시간 | ⑥⑦ |

**성공 기준:** 2 (a~d 통과) + 4 (±120° 기준 무효 점 비율·구멍 길이·grid/random 판정) 까지. 5·6 은 보너스.
**2 가 실패하면 바닥 주행 금지** (기준은 3장 ① 행).

**접속:** 노트북·Jetson 모두 학교 Wi-Fi (172.16.x.x) → **먼저 Jetson 화면에서 `hostname -I`** 로 IP 확인 (바뀔 수 있음) →
노트북 `~/.ssh/config` 의 HostName 과 다르면 그것만 수정 (HostKeyAlias 는 그대로) → `ssh jetson`.
안 되면 `ping <Jetson IP>`. 첫 접속 후 노트북에서 `ssh-copy-id -i ~/.ssh/id_ed25519.pub jetson`.

**Jetson**
- `git pull` 이 안 되면 노트북 레포를 rsync 로 복사. 옛 폴더는 `_old` 로 백업하되 **`src` 밖으로** (src 안에 두면 패키지 이름이 겹쳐 빌드 실패):
  ```bash
  ssh jetson 'mv -nT ~/f1tenth_ws/src/2026_AEL_Team1 ~/2026_AEL_Team1_old'   # 이미 _old 가 있으면 안 옮겨짐 → 확인
  ssh jetson 'ls -d ~/f1tenth_ws/src/2026_AEL_Team1'                         # "No such file" 이어야 다음 줄 실행
  rsync -av ~/2026_AEL_Team1 jetson:f1tenth_ws/src/
  ```
  `_old` 에 있던 현장 값(`vesc_team1.yaml`, `lidar_tea.yaml`)은 diff 로 보고 옮긴다
- launch 는 반드시 tmux 안에서. 수업 레포에 `COLCON_IGNORE`

**LiDAR:** 11/19 에 이미 드라이버로 `/scan` 받음 (1515점, 20 Hz, 정면 `ranges[757]` 근처 — 눈 확인용, 코드에 인덱스 하드코딩 금지).
`lidar_tea.yaml` 의 IP·포트가 그때 설정과 다르면 **그때 값에 맞춘다** (session_log 기록).

**비상정지:** RB 떼기 → LB + 스틱 중립 → 차체 들기 → 배터리 분리.
패드 전원 끄기·Ctrl+C 로 멈추는 것은 금지 (단계 2 의 c 시험에서 바퀴 띄우고 일부러 끄는 것만 예외).

**실측 추가 (단계 5)**
- [ ] 최대 조향각: 24° 인지 18° 인지, `servo_min`/`servo_max` 에서 잘리는지
- [ ] 바닥 → 레이저 창 높이: 13 cm 인지 17 cm 인지
- [ ] 상자 높이 (레이저 높이보다 낮으면 LiDAR 에 안 보임)

**진행 규칙 (Claude Code):** 차가 움직이는 명령(LB 조종·`/drive_auto` pub·gap_follow 실행 등)은 **사람이 RB 를 쥐고 확인해 준 뒤에만** 실행.
설치·시스템 변경은 먼저 물어보기.

---

## 1. 현재 상태

- 코드: main `cf4402c` 이후. `brian/*` 브랜치는 지웠다. Jetson 워크스페이스는 `~/f1tenth_ws` (데스크탑은 `~/sim_ws`)
- 구간2 LiDAR 설정 = `gap_safe.yaml` (center + fixed 1.0 m + half_width 0.20 + pp_lookahead_max 1.5). 실차 첫 주행용 덮어쓰기 = `car_first_run.yaml`
  (max_speed 0.5, debug on, 출력 `/drive_auto`)
- **전부 시뮬 결과뿐이다** (f1tenth_gym, 맵 `track_w1.0_b0.4`, 치수는 공지 그림으로 어림한 값):
  - 3바퀴 × 5회 → LiDAR 구간 15/15 통과, 상자 1/2/3 최소 여유 4.0 / 6.0 / 7.2 cm (맵 해상도 2 cm 단위)
  - 지연 100 ms · 노이즈 σ 0.05 · 점 30 % 무작위 누락 → 통과
  - **점 30 % 연속 구멍(burst) · 50 % 무작위 누락 → 0/5** (첫 상자 충돌). 50 % 라도 매 스캔 같은 각도(grid)면 통과
  - b0.5(틈 − 차폭 0.19 m)·통로 0.8 m → 실패
- 실차에서 아직 확인 안 된 것: deadman_gate 동작, RB 버튼 번호, TEA 드라이버 설정(IP·frame·방향), 차체 점, 누락 패턴, 조향 영점·최대각(servo 한계),
  차 앞 길이(0.446 은 사양 대칭 가정), Jetson 계산 시간
- 구동 구조: 자율주행 → `/drive_auto` → `deadman_gate`(RB 누르는 동안만) → `/drive` → ackermann_mux(사람 조종 `/teleop` LB 우선) → VESC.
  구조도 `docs/figures/node_graph_car.png`. **`deadman_gate` 가 `/drive` 에 항상 발행하므로 `/drive` 에 직접 pub 하지 말 것**

## 2. 오늘 실험 목적 (중요도 순)

1. **안전 경로 확인 (①)**: RB 떼면 즉시 정지, 명령·조이스틱 끊기면 0.3 s 안에 정지(`joy_timeout`·`cmd_timeout` 0.3), LB 사람 조종이 우선.
   끊김·노드 죽음 시험 a~d: 특히 **패드 전원만 끈 경우(c)** 와 **deadman_gate 가 죽은 경우(d)** — d 는 ackermann_mux 가 0 을 안 보내고
   전달만 멈추므로 VESC 자체 타임아웃에 달림
2. **TEA 점 누락 패턴 (③, 가장 중요)**: 시뮬에서 완주 여부를 가른 변수. 구멍 길이 분포와 `max_fill_gap`(5) 이 덮는 비율
3. 시뮬 가정값을 실측값으로: 차체 점(②), 최대 조향각·servo 한계(④), 앞 범퍼 길이(⑤)
4. 정지 상태에서 상자 인식 거리 (⑥): 시뮬 예상 = 상자가 약 1.0 m 안에 들어와야 목표가 비켜남
5. 0.5 m/s 상자 구간 (⑦): 위가 모두 통과했을 때만

## 3. 판단 기준

| 단계 | 통과 | 실패 시 |
|---|---|---|
| ① deadman | RB 뗌 → 즉시 정지, a 노드 kill·b 수신기 분리·c 패드 끔 → 0.3 s 안 정지, d deadman_gate kill → 1 s 안 정지, LB 우선 | **중단**. ②~⑦ 모두 하지 않음. c 실패 = joy 가 마지막 상태를 계속 보냄(유선 패드 등 대책), d 실패 = VESC Tool Timeout 줄이기 |
| ② LiDAR | ~20 Hz, ~1515점, 정면·좌·우 방향 맞음, `scan_probe --near 0.35` 에 `±135° 안!` 없음 | 방향: `lidar_tea.yaml`/`laser_yaw`. 차체 점: 부품 이동 또는 `scan_half_fov_deg` 축소(session_log 기록) |
| ③ 누락 | 구멍 대부분 1~5점(`fill_covered` 높음) 또는 grid | 6점+ 구멍이 많고 누락 ≥ 30 %, 또는 유효 < 0.5 random → ⑦ 은 상자 1개씩 RB 대기만. 데스크탑에서 실측 패턴으로 재평가 |
| ④ 조향 | 2 m 직진 옆 편차 ≤ 5 cm, 최대각 좌우 실측 | 최대각 ≠ 24° → `max_steering_angle_deg` 실측값으로 (pure pursuit 조향 상한) |
| ⑤ 길이 | 실측 기록 | 앞이 0.446 보다 3 cm+ 길면 시뮬 재평가 전까지 ⑦ 은 상자 하나씩 |
| ⑥ 인식 | 상자 ≤ 1.0 m 에서 목표가 틈 쪽으로 비켜남, 모서리 검출 | 0.6 m 까지 안 비켜나면 ⑦ 하지 않음 |
| ⑦ 주행 | 상자마다 개입 없이 통과, 눈대중 여유 ≥ 3 cm, 떨림 없음 | 개입한 bag·상자 번호 기록. 설정 바꾸지 말고 데스크탑 분석으로 |

## 4. 오늘 하지 말 것

- `max_speed` 0.5 초과, `gap_fast.yaml` (실차 사용 금지), mode_manager + 카메라 전체 미션 (오늘은 gap_follow 단독)
- 현장에서 gap_follow 알고리즘 파라미터 튜닝 (목표: 시뮬 가정 검증. 바꾸면 시뮬 결과와 비교가 안 됨). 예외: 하드웨어 실측값(RB 번호, 조향 영점·최대각, 차 길이, LiDAR 방향·frame)
- `/drive` 직접 pub, RB 를 테이프 등으로 고정

## 5. 결과 남기는 곳

- `docs/session_log.md` 에 "실차 — 2026-11-25" 항목: 바꾼 값(이전 → 이후), ①~⑦ 결과, 판단
- 분석 결과 csv: `sim_tools/results/holes_duct_*.csv`, `car1125*/summary.csv` (bag 자체는 커밋 안 함 — `.gitignore`)
- 하드웨어 값: `vesc_team1.yaml`, `lidar_tea.yaml`, `params.yaml`(`deadman_gate.button`, `vehicle`, `max_steering_angle_deg`), `car_day_checklist.md` TODO 표
- 커밋은 작업 단위로 나눠 main 에 push. 돌아와서 데스크탑에서: ③ 패턴으로 `eval_gap_follow.py --dropout-mode` 재평가, ⑤ 길이로 재평가, bag 재생
