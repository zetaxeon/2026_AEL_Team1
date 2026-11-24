# 실차 체크리스트 (혼자 진행용, 실차 테스트 11/25)

> 브랜치 **main**. 노트북 Claude Code 에 넘길 상황 설명은 `docs/handoff_car_day.md`.
> 순서: 0 준비 → **① 바퀴 띄우고 deadman** → **② LiDAR /scan·차체 점** → **③ bag 녹화 + 누락 패턴 (가장 중요)**
> → ④ 조향 영점·최대 조향각 → ⑤ 앞 범퍼 길이 실측 → ⑥ 상자 인식 거리 (차 정지) → ⑦ 0.5 m/s 상자 구간.
> 각 단계의 **통과 기준**을 못 넘으면 다음 단계로 가지 않는다 (③ 결과는 ⑦ 진행 여부만 정함, 아래 ③ 참고).
> **TODO** = 현장에서 확인할 값. 확인하면 이 파일·해당 yaml 을 고치고 `docs/session_log.md` 에 기록.
> gap_follow 설정은 **시뮬 결과만 있음** (`docs/gap_follow_sim.md` 맨 위). ⑥ 전까지는 자율주행 노드를 띄우지 않는다.

**구동 구조 (11/24 deadman 이후)**
- 자율주행 명령은 `/drive_auto` 로 보낸다 → `deadman_gate` 가 **RB 를 누르는 동안만** `/drive` 로 넘김.
  RB 를 떼거나, `/joy` 가 0.3 s 끊기거나, `/drive_auto` 가 0.3 s 끊기면 속도 0 (50 Hz 로 계속 발행).
- `deadman_gate` 자체가 죽으면 0 을 보낼 노드가 없다 → ackermann_mux 는 전달만 멈춤 → VESC 자체 타임아웃에 맡겨짐 (① d 시험)
- `deadman_gate` 는 `/drive` 에 **항상 50 Hz 로 발행**한다 (안 누르면 0). 그래서 **`/drive` 에 직접 `ros2 topic pub` 하지 말 것** — 두 발행이 섞여 덜컥거림.
- 사람 조종 = **LB 누르고 스틱** (`/teleop`, mux 우선순위 100 > `/drive` 10).

**안전 규칙 (매 단계)**
- **정지 = RB 떼기.** 그래도 움직이면 **LB 누르고 스틱 중립** → Ctrl+C → 최후엔 배터리 분리
- 구동 시험(①·④-1)은 **바퀴를 띄운 상태**로 먼저. 바닥 주행은 0.5 m/s 이하
- 조이스틱은 `joy_teleop_slow.yaml` (스틱 끝 1 m/s). f1tenth 기본값은 스틱 끝 5 m/s

---

## 0. 준비 (Jetson)

터미널마다 처음에 한 번:
```bash
source /opt/ros/humble/setup.bash
source ~/f1tenth_ws/install/setup.bash
export ROS_DOMAIN_ID=0        # TODO 현장: 노트북으로 RViz 볼 거면 노트북도 같은 번호
T=~/f1tenth_ws/src/2026_AEL_Team1/team1_bringup/config
```

코드 받기 (**main**, brian/* 브랜치는 지움):
```bash
cd ~/f1tenth_ws/src/2026_AEL_Team1 && git status -sb      # 지금 브랜치·안 커밋한 수정 확인
git fetch && git checkout main && git pull               # brian/gap-follow 면 반드시. main 이어도 실행
git log -1 --oneline                                     # GitHub main 최신 커밋과 같은지
```
- [ ] 브랜치가 `main`. 안 커밋한 수정 때문에 checkout·pull 이 막히면 지우지 말고 `git diff` 로 보고 `git stash` 후 다시 (VESC·LiDAR 현장 값일 수 있음)

수업 레포와 패키지 이름 겹침 확인 (수업 레포에도 `gap_follow` 가 있음 → colcon 이 `Duplicate package names` 로 빌드 실패):
```bash
cd ~/f1tenth_ws && L=src/2026_lecture_ailab_wall_gap_follow
if [ -d $L ]; then ls $L/COLCON_IGNORE; else echo "수업 레포 없음 (OK)"; fi
[ -d $L ] && touch $L/COLCON_IGNORE                      # COLCON_IGNORE 가 없을 때만. 수업 레포는 빌드에서 빠짐 (파일만 지우면 되돌아감)
colcon list --names-only --base-paths src | sort | uniq -d   # 아무것도 안 나와야 함
```
- [ ] 수업 레포가 있으면 `COLCON_IGNORE` 있음, 겹치는 이름 없음

빌드:
```bash
cd ~/f1tenth_ws && colcon build --symlink-install --packages-select gap_follow mode_manager lane_follow team1_bringup
source ~/f1tenth_ws/install/setup.bash
ros2 pkg executables team1_bringup        # deadman_gate 가 보여야 함
ros2 pkg executables gap_follow           # gap_follow_node 가 보여야 함 (reactive_node 만 보이면 수업 패키지)
ros2 pkg prefix gap_follow                # ~/f1tenth_ws/install/gap_follow 여야 함. 아니면 ~/.bashrc 의 수업 레포 source 확인
```

필요한 패키지:
```bash
for p in f1tenth_stack ydlidar_ros2_driver vesc_driver vesc_ackermann ackermann_mux joy joy_teleop; do printf '%-22s ' $p; ros2 pkg prefix $p 2>&1; done
```
- `ydlidar_ros2_driver` 가 없으면 (인터넷·sudo 필요, 시간 걸림):
  ```bash
  cd ~ && git clone https://github.com/YDLIDAR/YDLidar-SDK.git && cd YDLidar-SDK && mkdir -p build && cd build && cmake .. && make -j4 && sudo make install
  cd ~/f1tenth_ws/src && git clone -b humble https://github.com/YDLIDAR/ydlidar_ros2_driver.git
  cd ~/f1tenth_ws && colcon build --symlink-install --packages-select ydlidar_ros2_driver && source install/setup.bash
  ```

TEA 이더넷 (TEA 기본 IP 192.168.0.11, 포트 8090 — `team1_bringup/config/lidar_tea.yaml`):
```bash
ip -br addr                                  # TODO 현장: LiDAR 랜선 꽂힌 인터페이스 이름 (예: eth0, enP8p1s0)
sudo nmcli con add type ethernet ifname eth0 con-name tea ipv4.method manual ipv4.addresses 192.168.0.100/24   # eth0 → 위 이름
sudo nmcli con up tea
ping -c 3 192.168.0.11                       # 응답 있어야 함. 없으면 LiDAR 전원·랜선·IP(TODO) 확인
```

VESC 포트·설정을 레포로 복사 (1회차 캘리브레이션 값이 Jetson f1tenth_stack 에 있다고 가정 — TODO 확인):
```bash
ls -l /dev/sensors/vesc /dev/ttyACM* 2>/dev/null
cp $(ros2 pkg prefix f1tenth_stack)/share/f1tenth_stack/config/vesc.yaml $T/vesc_team1.yaml
grep -nE "port|speed_to_erpm_gain|steering_angle_to_servo|servo_m(in|ax)" $T/vesc_team1.yaml
```
- `port` 가 위 `ls` 결과와 다르면 `vesc_team1.yaml` 에서 고침. 아래부터 `vesc_config:=$T/vesc_team1.yaml`

---

## ① 바퀴 띄우고 구동 + deadman 확인

차를 받침대에 올려 **바퀴가 뜬 상태**로.

터미널 A:
```bash
ros2 launch team1_bringup car_bringup_launch.py use_lidar:=false \
  vesc_config:=$T/vesc_team1.yaml joy_config:=$T/joy_teleop_slow.yaml
```
- [ ] 로그에 `deadman_gate: buttons[5] 누르는 동안만 /drive_auto → /drive` + `정지: no_cmd` 또는 `released`

터미널 B — 패드 번호 (TODO 현장: LB=buttons[4], **RB=buttons[5]**, 속도=axes[1], 조향=axes[2]):
```bash
ros2 topic echo /joy --field buttons      # RB 누를 때 바뀌는 칸 번호
ros2 topic echo /joy --field axes
```
- RB 번호가 5 가 아니면: `params.yaml` `deadman_gate.button` 고치고 터미널 A 다시 실행

**사람 조종 (LB 누른 채):**
- [ ] 왼쪽 스틱 앞 → 바퀴 **앞으로** / 뒤 → 뒤로. 반대면 `speed_to_erpm_gain` 부호 (TODO)
- [ ] 오른쪽 스틱 왼쪽 → 앞바퀴 **왼쪽**. 반대면 `steering_angle_to_servo_gain` 부호 (TODO)
- [ ] LB 떼면 바로 멈춤

**deadman (자율주행 경로).** 터미널 B — 가짜 자율주행 명령 0.3 m/s 를 계속 보냄:
```bash
ros2 topic pub -r 20 /drive_auto ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 0.3, steering_angle: 0.0}}"
```
- [ ] RB **안 누름** → 바퀴 안 돎 (터미널 A `정지: released`)
- [ ] RB **누름** → 바퀴 돎 (`통과 (자율주행)`)
- [ ] RB **뗌** → **즉시** 멈춤  ← 핵심
- [ ] 다시 pub, RB 누른 채 **LB 누르고 스틱 중립** → 멈춤 (사람 조종 우선)
- [ ] 명령이 VESC 로 가는지: `ros2 topic echo /ackermann_drive --field drive` (TODO: 토픽 이름 확인)

**끊김·노드 죽음 시험 (바퀴 띄운 채, 터미널 B 의 0.3 m/s pub 을 켜 두고 RB 누른 채 시작).**
각 시험 뒤 원래대로 되돌리고(pub 다시 켜기 / 터미널 A 재실행) 다음 시험. 멈출 때까지 걸린 시간을 눈대중으로 기록.

먼저 준비 확인 (터미널 C):
```bash
ros2 topic hz /joy                          # 패드를 안 만져도 ~20 Hz 여야 함 (autorepeat). 0 이면 RB 를 가만히 눌러도 0.3 s 마다 끊김
ros2 param list /ackermann_mux | grep -i timeout && ros2 param get /ackermann_mux topics.navigation.timeout   # TODO: 노드 이름·값 기록 (f1tenth 기본 0.2 예상)
```

| # | 상황 | 하는 법 | 기대 | 터미널 A 로그 |
|---|---|---|---|---|
| a | 자율주행 노드 죽음 (gap_follow 대신 pub) | 터미널 C: `pkill -9 -f "ros2 topic pub"` | 0.3 s 안 정지 | `정지: cmd_stale` |
| b | 조이스틱 수신기 분리 | USB 수신기 뽑기 | 0.3 s 안 정지 | `정지: joy_stale` |
| c | **패드 전원만 끔** (수신기는 꽂힘) | 패드 전원 스위치 끄기 / 배터리 빼기 | 0.3 s 안 정지 | `joy_stale` 또는 `released` |
| d | **deadman_gate 죽음** | 터미널 C: `pkill -9 -f deadman_gate` | mux 타임아웃(0.2 s) 뒤 **VESC 가 멈추는지** | 로그 없음 (노드가 죽음) |

- c 에서 **바퀴가 계속 돌면**: joy 노드가 꺼진 패드의 마지막 상태(RB 눌림)를 계속 보내는 것 → deadman 이 못 막음. **⑦ 하지 않음**,
  `ros2 topic echo /joy --field buttons` 로 확인하고 기록 (대책: 패드 대신 유선 패드, 또는 joy 메시지 내용이 안 바뀌는 시간 감시를 deadman_gate 에 추가)
- d 에서 ackermann_mux 는 입력이 끊기면 **0 을 보내지 않고 전달을 멈춘다** → 그 뒤는 VESC 펌웨어 자체 타임아웃(VESC Tool App 설정 Timeout, TODO 값 확인).
  1 s 이상 계속 돌면 VESC Tool 에서 Timeout 을 0.3 s 근처로 줄이고 기록. 그동안의 비상 정지는 **LB + 스틱 중립**(teleop 이 0 을 보냄)
- d 뒤에는 deadman_gate 가 없으니 **터미널 A 를 Ctrl+C 하고 다시 실행**

**통과 기준:** RB 떼면 즉시, a·b·c 는 0.3 s 안(눈으로 거의 즉시) 정지, d 는 1 s 안 정지(또는 VESC 타임아웃 조정 후).
하나라도 안 되면 **여기서 중단**하고 원인부터.

---

## ② LiDAR /scan + 차체 점

터미널 A (① 것 Ctrl+C 후 LiDAR 포함):
```bash
ros2 launch team1_bringup car_bringup_launch.py \
  vesc_config:=$T/vesc_team1.yaml joy_config:=$T/joy_teleop_slow.yaml
```
터미널 B:
```bash
ros2 topic hz /scan                                   # 20 Hz 근처
python3 ~/f1tenth_ws/src/2026_AEL_Team1/sim_tools/scan_probe.py --near 0.35
```
- [ ] 20 Hz 근처, 약 1515점, −180~+180°, `frame=laser_frame` (TODO: 다르면 `lidar_tea.yaml` frame_id 와 launch `laser_frame:=`)
- [ ] 차 **정면** 30 cm 에 손/상자 → `정면` 값만 0.3 근처
- [ ] 차 **왼쪽** → `+90(왼)` 만, 오른쪽 → `-90(오)` 만 작아짐.
      좌우 반대면 `lidar_tea.yaml` `reversion`/`inverted`, 앞뒤 반대면 launch `laser_yaw:=3.14159` (TODO)
- [ ] **차체 점**: 차 주변 35 cm 안을 비우고 `0.35 m 안 점` 확인. **`±135° 안!` 이 뜨면 안 됨**
      (뜨면 그 각도의 부품 위치를 옮기거나 `scan_half_fov_deg` 를 줄임 — gap_follow·mode_manager 가 그 점을 벽으로 봄)
- [ ] 유효 비율 기록 (11/19 정지 상태 관찰 약 0.5, scan_view.py 로 1515점·20 Hz — 비율은 추정, 실측 전. 오늘 bag 으로 첫 실측) → `session_log.md`

RViz (Jetson 모니터 또는 같은 ROS_DOMAIN_ID 노트북, **일반 터미널**):
```bash
rviz2 -d $(ros2 pkg prefix team1_bringup)/share/team1_bringup/rviz/gap_debug.rviz -f laser_frame
```
- [ ] `/scan` 이 덕트 벽 모양. 유리·반사면에서 점이 끊기는지 메모

**통과 기준:** 방향 맞음 + ±135° 안 차체 점 없음.

---

## ③ bag 녹화 + 누락 패턴 (가장 중요)

시뮬 결과가 누락 **패턴**에 따라 갈린다: 30 % random·50 % grid 는 통과, **30 % burst(연속 구멍)·50 % random 은 0/5**.
실제 TEA 패턴이 어느 쪽인지가 ⑦ 진행 여부를 정한다.

② 터미널 A 그대로. 덕트 안에서 (a) 정지 10초, (b) 손으로 밀거나 LB 조종 0.5 m/s 이하로 통로 → 상자 → 커브 2~3회.

터미널 C:
```bash
mkdir -p ~/bags && cd ~/bags
ros2 bag record -o duct_0 /scan /tf /tf_static /odom /joy /teleop /drive /ackermann_drive
```
바로 분석:
```bash
cd ~/f1tenth_ws/src/2026_AEL_Team1
python3 sim_tools/scan_holes.py ~/bags/duct_0 --fov 120 --out sim_tools/results/holes_duct_0.csv
python3 sim_tools/analyze_car_bag.py ~/bags/duct_0 --out sim_tools/results/car1125
```
- [ ] 기록: 유효 비율, 구멍 길이 히스토그램·평균·최대, **`max_fill_gap=5` 가 덮는 누락 점 비율**, 인덱스별 누락 빈도(1.0 근처 = grid)
- [ ] bag 을 USB/노트북으로 복사

**판단 (⑦ 진행 여부)** — 자세한 근거 `docs/handoff_car_day.md`
| scan_holes 결과 | 시뮬 대응 | ⑦ |
|---|---|---|
| 구멍 대부분 1~5점 (max_fill_gap 이 누락 점 대부분을 덮음), 또는 매 스캔 같은 인덱스(grid) | random 30 % / grid 50 % → 5/5 | 진행 |
| 6점 이상 구멍이 많음 (덮는 비율 낮음), 누락 30 % 이상 | burst 30 % → **0/5** | ⑦ 은 **상자 1개, LB 대기**로만. 데스크탑에서 `--dropout-mode burst --dropout-burst <실측 평균>` 재평가 후 대책 |
| 유효 비율 < 0.5 이고 random | random 50 % → **0/5** | 위와 같음 |

---

## ④ 조향 영점·최대 조향각

**④-1 영점 (바퀴 띄우고).** ② 터미널 A 그대로. 터미널 B:
```bash
ros2 topic pub -r 20 /drive_auto ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 0.0, steering_angle: 0.0}}"
```
RB 누른 채:
- [ ] 앞바퀴가 차체와 평행. 아니면 `vesc_team1.yaml` `steering_angle_to_servo_offset` 을 0.01 씩 → 터미널 A 재실행 (TODO: 이전 값 기록)

**④-2 최대 조향각 (바퀴 띄우고).** `steering_angle` 을 0.419 (= 24°), −0.419 로 바꿔 같은 명령, RB 누른 채:
- [ ] 좌·우 앞바퀴 각도를 각도기/휴대폰으로 측정 → `session_log.md`
- [ ] 24° 보다 작으면: `vesc_team1.yaml` 의 `servo_min`/`servo_max` 가 막는지 확인.
      (f1tenth 기본값 gain −1.2135·offset 0.5304·servo 0.15~0.85 라면 계산상 약 18° 에서 잘림 — **값 확인 필요**)
- [ ] 실제 최대각 ≠ 24° 면 `params.yaml` `gap_follow.max_steering_angle_deg` 를 실측값으로 (CLAUDE.md 실측 24° 도 고침)

**④-3 바닥 직진.** 2 m 테이프 직선 위에 차, 터미널 B 를 speed 0.5·steering 0.0 으로 pub, RB 4초:
- [ ] 2 m 에 옆으로 5 cm 이내. 아니면 offset 조정 반복
- [ ] (선택) 최대 조향 원: speed 0.3·steering 0.419 로 RB, 뒷축 중심이 그리는 원 지름 D → 실제 δ = atan(0.33 / (D/2)). 24° 면 D ≈ 1.48 m
- [ ] 최종 offset 을 `vesc_team1.yaml` 에 저장, `session_log.md` 에 이전/이후 값

---

## ⑤ 앞 범퍼 길이 실측 (뒷축 기준)

줄자로 **뒷축 중심(뒷바퀴 축 선)** 에서:
- [ ] 앞 범퍼 끝까지 = `car_front` (지금 0.446 = 사양 전체 길이 0.568 대칭 가정)
- [ ] 뒤 범퍼 끝까지 = `car_rear` (지금 0.122)
- [ ] (가능하면) 바닥 → 뒷축 중심 높이 → launch `laser_z:=0.13-이 값`
- [ ] (확인) 뒷축 → LiDAR 중심 0.29, 차폭 0.31

`params.yaml` `vehicle:` 고치기. **앞쪽이 0.446 보다 3 cm 이상 길면** 시뮬 여유가 줄 수 있으니 ⑦ 은 0.5 m/s 상자 하나씩만, 데스크탑에서 재평가:
```bash
cd ~/sim_ws/src/2026_AEL_Team1 && git pull
python3 sim_tools/eval_gap_follow.py -n 5 --laps 3 --tag safe_carmeas --out sim_tools/results/exp_carmeas \
  --overrides team1_bringup/config/gap_safe.yaml --maps track_w1.0_b0.4
```

---

## ⑥ 상자 인식 거리 (차 정지)

차는 **움직이지 않는다**: `max_speed:=0.0` + RB 안 누름 (이중). gap_follow 판단만 본다.
덕트 통로 가운데에 차를 놓고, 상자를 한쪽 벽에 붙여(시뮬 b0.4 = 통로 폭의 40 %) **LiDAR → 상자 앞면 거리**를 바꿔 가며 녹화.

터미널 A (② 것 그대로), 터미널 B:
```bash
ros2 run gap_follow gap_follow_node --ros-args \
  --params-file $T/params.yaml --params-file $T/gap_safe.yaml --params-file $T/car_first_run.yaml -p max_speed:=0.0
```
- [ ] 로그 `algorithm=improved`, `callback ... mean=?ms` (TODO: Jetson 계산 시간, 50 ms 보다 훨씬 작아야 함)

거리마다 (2.0 / 1.5 / 1.2 / 1.0 / 0.8 / 0.6 m) 터미널 C 에서 5초씩:
```bash
cd ~/bags && timeout 5 ros2 bag record -o box_d1.0 /scan /gap/scan_pre /gap/scan_ext /gap/breakpoints /gap/target /drive_auto
```
분석:
```bash
cd ~/f1tenth_ws/src/2026_AEL_Team1 && python3 sim_tools/analyze_car_bag.py ~/bags/box_d* --out sim_tools/results/car1125_box
```
- [ ] bag 마다 summary 의 `front_median`(앞 장애물 거리) · `alpha_median`(목표 각도, + = 왼쪽) 를 표로 → `session_log.md`
- [ ] 상자 모서리에 노란 구(`/gap/breakpoints`)가 찍히는지 (RViz)
- 시뮬 기대: 틈 기준 fixed 1.0 m 라 **상자가 약 1.0 m 안에 들어와야** 목표가 상자 반대쪽으로 비켜남 (docs 7-5 원인 2)

**통과 기준:** 1.0 m 이하에서 목표가 상자 반대쪽(틈 쪽)으로 비켜남 + 모서리 검출. 0.6 m 까지도 안 비켜나면 ⑦ 하지 않음.

---

## ⑦ 0.5 m/s 상자 구간

gap_follow 만 (mode_manager·카메라 없음). `car_first_run.yaml` = gap_safe + `max_speed` 0.5 + debug + 출력 `/drive_auto`.
차를 덕트 입구, 첫 상자 앞 2 m 이상에 통로 방향으로.

터미널 C — **먼저** 녹화:
```bash
cd ~/bags && ros2 bag record -o safe05_0 /scan /tf /tf_static /odom /joy /teleop /drive_auto /drive /ackermann_drive \
  /gap/scan_pre /gap/scan_ext /gap/breakpoints /gap/target /rosout
```
터미널 B (⑥ 것 Ctrl+C 후, `max_speed:=0.0` **빼고**):
```bash
ros2 run gap_follow gap_follow_node --ros-args \
  --params-file $T/params.yaml --params-file $T/gap_safe.yaml --params-file $T/car_first_run.yaml
```
- [ ] 로그 `max_speed=0.50`
- [ ] **RB 를 누르면 출발, 떼면 정지.** 상자에 닿을 것 같으면 RB 떼기 (안 서면 LB + 스틱 중립)
- [ ] 처음 2~3회는 상자 하나 통과 → RB 뗌. 그다음 상자 3개 연속
- [ ] 관찰: 상자 옆 여유(눈대중 cm), 떨림, 감속 여부 → `session_log.md`
- [ ] 끝나면 터미널 B·C Ctrl+C. 분석:
  ```bash
  python3 sim_tools/analyze_car_bag.py ~/bags/safe05_* --moving --out sim_tools/results/car1125_run
  ```

**통과 기준:** 상자마다 RB 개입 없이 통과, 눈대중 여유 ≥ 3 cm, 좌우 떨림 없음. 개입이 필요했으면 그 bag 이름과 상자 번호 기록.

---

## 끝나고

- [ ] `docs/session_log.md` 에 회차 기록 (RB 번호, VESC offset·servo 한계·포트, LiDAR IP·frame·방향, 최대 조향각, car_front/rear, ③⑥⑦ 결과)
- [ ] 바뀐 파일 커밋·push (main)
  ```bash
  cd ~/f1tenth_ws/src/2026_AEL_Team1 && git add -A team1_bringup docs sim_tools/results && git commit -m "실차 11/25: <요약>" && git push
  ```
- [ ] bag 을 데스크탑으로 → `ros2 launch team1_bringup bag_replay_launch.py bag:=~/bags/safe05_0`

### TODO 모음 (현장에서 확인)
| 항목 | 지금 값 | 파일 |
|---|---|---|
| 데드맨 버튼 번호 (RB) | 5 | `config/params.yaml` deadman_gate.button |
| LiDAR IP / 포트 | 192.168.0.11 / 8090 (TEA 공식 기본) | `config/lidar_tea.yaml` |
| Jetson 이더넷 인터페이스·IP | eth0 / 192.168.0.100 (가정) | 0단계 nmcli |
| LiDAR frame_id | laser_frame | `lidar_tea.yaml`, launch `laser_frame:=` |
| LiDAR 방향 (reversion/inverted, yaw) | true / true / 0 | `lidar_tea.yaml`, launch `laser_yaw:=` |
| LiDAR TF z | 0.13 (바닥 기준) | launch `laser_z:=` |
| VESC 포트 | /dev/sensors/vesc (f1tenth 기본) | `config/vesc_team1.yaml` |
| 조향 영점·게인·servo 한계, ERPM 게인 | f1tenth 기본 0.5304 / −1.2135 / 4614 (팀 캘리브레이션 값 확인) | `config/vesc_team1.yaml` |
| 최대 조향각 | 24° (실측 11/19, servo 한계 확인 전) | `params.yaml` max_steering_angle_deg |
| 조이스틱 축·버튼 번호, device_id | axes[1] 속도, axes[2] 조향, LB=4, RB=5, js0 | `config/joy_teleop_slow.yaml`, params.yaml |
| 차 앞·뒤 길이 | 0.446 / 0.122 (사양값 대칭 가정) | `config/params.yaml` vehicle |
| ROS_DOMAIN_ID | 0 | 터미널 |
