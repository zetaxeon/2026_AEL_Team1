# 실차 첫날 체크리스트 (혼자 진행용)

> 브랜치 `brian/car-bringup`. 순서: 0 준비 → 1 바퀴 띄우고 구동 → 2 LiDAR RViz → 3 bag 녹화 → 4 조향 영점 → 5 앞뒤 길이 실측 → 6 safe 0.5 m/s 상자 구간.
> **TODO** 표시는 현장에서 확인할 값. 확인하면 이 파일과 해당 yaml 을 고치고 `docs/session_log.md` 에 기록.
> gap_follow 설정은 **시뮬 결과만 있음** (`docs/gap_follow_sim.md` 맨 위). 6단계 전까지는 자율주행 노드를 띄우지 않는다.

**안전 규칙 (매 단계)**
- **비상 정지 = 조이스틱 LB 누르고 스틱 중립.** LB 를 누르면 `/teleop`(우선순위 100)이 `/drive`(10)를 덮어서 속도 0 이 나감. 그다음 Ctrl+C, 최후엔 배터리 분리
- 구동 시험(1·4단계)은 **바퀴를 띄운 상태**로 먼저. 바닥 주행은 0.5 m/s 이하
- 조이스틱은 `joy_teleop_slow.yaml` 로 (스틱 끝 1 m/s). f1tenth 기본값은 스틱 끝 5 m/s

---

## 0. 준비 (Jetson)

터미널마다 처음에 한 번:
```bash
source /opt/ros/humble/setup.bash
source ~/f1tenth_ws/install/setup.bash
export ROS_DOMAIN_ID=0        # TODO 현장: 노트북으로 RViz 볼 거면 노트북도 같은 번호
```

코드 받기·빌드:
```bash
cd ~/f1tenth_ws/src/2026_AEL_Team1 && git fetch && git checkout brian/car-bringup && git pull
cd ~/f1tenth_ws && colcon build --symlink-install --packages-select gap_follow mode_manager lane_follow team1_bringup
source ~/f1tenth_ws/install/setup.bash
```

필요한 패키지가 있는지:
```bash
for p in f1tenth_stack ydlidar_ros2_driver vesc_driver vesc_ackermann ackermann_mux joy joy_teleop; do printf '%-22s ' $p; ros2 pkg prefix $p 2>&1; done
```
- `ydlidar_ros2_driver` 가 없으면 (인터넷·sudo 필요, 시간 걸림 — 가능하면 전날):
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

VESC 포트:
```bash
ls -l /dev/sensors/vesc /dev/ttyACM* 2>/dev/null    # TODO 현장: f1tenth vesc.yaml 기본 port=/dev/sensors/vesc (udev 규칙 필요)
```
팀 VESC 설정을 레포로 복사해서 기록 (1회차 캘리브레이션 값이 Jetson 의 f1tenth_stack 에 있다고 가정 — TODO 현장 확인):
```bash
cp $(ros2 pkg prefix f1tenth_stack)/share/f1tenth_stack/config/vesc.yaml ~/f1tenth_ws/src/2026_AEL_Team1/team1_bringup/config/vesc_team1.yaml
grep -nE "port|speed_to_erpm_gain|steering_angle_to_servo" ~/f1tenth_ws/src/2026_AEL_Team1/team1_bringup/config/vesc_team1.yaml
```
- `port` 가 위 `ls` 결과와 다르면 `vesc_team1.yaml` 에서 고침. 아래부터 `vesc_config:=` 로 이 파일을 씀

이후 반복해서 쓰는 변수 (터미널마다):
```bash
T=~/f1tenth_ws/src/2026_AEL_Team1/team1_bringup/config
```

---

## 1. 바퀴 띄우고 구동 확인 (LiDAR 없이)

차를 받침대에 올려 **바퀴가 뜬 상태**로.

터미널 A:
```bash
ros2 launch team1_bringup car_bringup_launch.py use_lidar:=false \
  vesc_config:=$T/vesc_team1.yaml joy_config:=$T/joy_teleop_slow.yaml
```
터미널 B — 패드 버튼·축 번호 확인 (TODO 현장: LB=buttons[4], 속도=axes[1], 조향=axes[2] 인지):
```bash
ros2 topic echo /joy --field axes
ros2 topic echo /joy --field buttons
```
확인할 것 (LB 누른 채):
- [ ] 왼쪽 스틱 앞 → 바퀴 **앞으로** 돎 / 뒤 → 뒤로. 반대면 `speed_to_erpm_gain` 부호 (TODO)
- [ ] 오른쪽 스틱 왼쪽 → 앞바퀴 **왼쪽**으로. 반대면 `steering_angle_to_servo_gain` 부호 (TODO)
- [ ] LB 떼면 바로 멈춤
- [ ] 명령이 VESC 로 가는지: `ros2 topic echo /ackermann_drive --field drive`

자율주행 경로(`/drive`) 확인 — **LB 떼고**, 3초만 0.3 m/s:
```bash
timeout 3 ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 0.3, steering_angle: 0.0}}"
```
- [ ] 3초 돌고 멈춤 (mux 타임아웃 0.2 s). 안 멈추면 LB + 스틱 중립 → 원인 확인 전 다음 단계 금지
- [ ] 돌고 있는 중에 LB 누르면 바로 멈춤 (조이스틱이 우선)

---

## 2. LiDAR RViz 확인

터미널 A (1단계 것 Ctrl+C 후, 이번엔 LiDAR 포함):
```bash
ros2 launch team1_bringup car_bringup_launch.py \
  vesc_config:=$T/vesc_team1.yaml joy_config:=$T/joy_teleop_slow.yaml
```
터미널 B — 주기·점 수·방향:
```bash
ros2 topic hz /scan                                   # 20 Hz 근처
python3 ~/f1tenth_ws/src/2026_AEL_Team1/sim_tools/scan_probe.py
```
확인할 것 (`scan_probe.py` 출력 보면서):
- [ ] 20 Hz 근처, 약 1515점, −180~+180°, `frame=laser_frame` (TODO: 다르면 `lidar_tea.yaml` frame_id 와 launch `laser_frame:=` 맞추기)
- [ ] 차 **정면** 30 cm 에 손/상자 → `정면` 값만 0.3 근처로
- [ ] 차 **왼쪽** → `+90(왼)` 만, 오른쪽 → `-90(오)` 만 작아짐.
      좌우가 반대면 `lidar_tea.yaml` 의 `reversion`/`inverted` 바꿔 보기, 앞뒤가 반대면 launch `laser_yaw:=3.14159` (TODO)
- [ ] 유효 비율 기록 (이전 측정 약 0.5) → `session_log.md`
- [ ] 15 cm 안 가짜 점이 안 보임 (`range_min` 0.15)

RViz (Jetson 모니터 또는 같은 ROS_DOMAIN_ID 의 노트북):
```bash
rviz2 -d $(ros2 pkg prefix team1_bringup)/share/team1_bringup/rviz/gap_debug.rviz -f laser_frame
```
- [ ] `/scan`(흰색)이 덕트 벽 모양으로 보임. 유리·반사면에서 점이 끊기는지 메모

---

## 3. bag 녹화 (누락 패턴 확인용, #5)

2단계 터미널 A 그대로. 차를 **손으로 밀거나** 조이스틱(LB)으로 0.5 m/s 이하로 덕트 통로 → 상자 구간 → 커브를 지나가며 녹화.

터미널 C:
```bash
mkdir -p ~/bags && cd ~/bags
ros2 bag record -o duct_0 /scan /tf /tf_static /odom /joy /teleop /drive /ackermann_drive
```
(Ctrl+C 로 끝. 정지 상태 10초 + 통과 2~3회 권장. 이름은 duct_1, duct_2 … 로)

바로 누락 패턴 확인:
```bash
python3 ~/f1tenth_ws/src/2026_AEL_Team1/sim_tools/scan_holes.py ~/bags/duct_0 --fov 120 \
  --out ~/f1tenth_ws/src/2026_AEL_Team1/sim_tools/results/holes_duct_0.csv
```
- [ ] 유효 비율, 구멍 길이 히스토그램, `max_fill_gap=5 로 보간되는 누락 점 비율`, 인덱스별 누락 빈도(1.0 근처면 grid 패턴) → `session_log.md`, #5
- [ ] bag 을 USB/노트북으로 복사 (데스크탑에서 `bag_replay_launch.py` 로 다시 보려고)

---

## 4. 조향 영점

**4-1 바퀴 띄우고 눈으로.** 2단계 터미널 A 그대로, LB 떼고:
```bash
timeout 5 ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 0.0, steering_angle: 0.0}}"
```
- [ ] 앞바퀴가 차체와 평행. 아니면 `vesc_team1.yaml` 의 `steering_angle_to_servo_offset` 을 0.01 씩 바꾸고 터미널 A 다시 실행 (TODO: 지금 값 기록)

**4-2 바닥에서 직진.** 평평한 바닥에 2 m 테이프 직선, 차를 선 위에 맞추고:
```bash
timeout 4 ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 0.5, steering_angle: 0.0}}"
```
- [ ] 약 2 m 가서 선에서 옆으로 벗어난 거리 측정. 왼쪽으로 휘면 offset 을 반대 방향으로 조정 → 반복. 2 m 에 5 cm 이내면 OK
- [ ] 최종 offset 을 `vesc_team1.yaml` 에 저장, `session_log.md` 에 이전/이후 값

---

## 5. 앞·뒤 길이 실측 (뒷축 기준)

줄자로 **뒷축 중심(뒷바퀴 축 선)** 에서:
- [ ] 앞 범퍼 끝까지 = `car_front` (지금 0.446 = 사양 전체 길이 0.568 대칭 가정)
- [ ] 뒤 범퍼 끝까지 = `car_rear` (지금 0.122)
- [ ] (가능하면) 바닥 → 뒷축 중심 높이 → 2단계 launch `laser_z:=0.13-이 값`
- [ ] (확인) 뒷축 → LiDAR 중심 0.29, 차폭 0.31

`team1_bringup/config/params.yaml` 의 `vehicle:` 섹션 고치기:
```bash
nano ~/f1tenth_ws/src/2026_AEL_Team1/team1_bringup/config/params.yaml    # vehicle: car_front / car_rear
```
나중에 데스크탑에서 시뮬 재확인 (차 외곽만 바뀜):
```bash
cd ~/sim_ws/src/2026_AEL_Team1 && git pull
for p in safe fast; do python3 sim_tools/eval_gap_follow.py -n 5 --laps 3 --tag ${p}_carmeas \
  --out sim_tools/results/exp_carmeas --overrides team1_bringup/config/gap_$p.yaml --maps track_w1.0_b0.4; done
python3 sim_tools/summarize_results.py sim_tools/results/exp_carmeas
```

---

## 6. safe 저속(0.5 m/s) 상자 구간

mode_manager·카메라 없이 **gap_follow 만** `/drive` 로. 차를 **LiDAR 구간(덕트) 입구**, 첫 상자 앞 2 m 이상 떨어진 곳에 통로 방향으로 놓는다.
(`car_first_run.yaml`: gap_safe + `max_speed` 0.5 + debug 토픽)

터미널 A (2단계 것 그대로 켜 둠):
```bash
ros2 launch team1_bringup car_bringup_launch.py \
  vesc_config:=$T/vesc_team1.yaml joy_config:=$T/joy_teleop_slow.yaml
```
터미널 C — **먼저** 녹화 시작:
```bash
cd ~/bags && ros2 bag record -o safe05_0 /scan /tf /tf_static /odom /joy /teleop /drive /ackermann_drive \
  /gap/scan_pre /gap/scan_ext /gap/breakpoints /gap/target /rosout
```
터미널 B — **LB 잡은 채로** 실행 (LB 누르고 있으면 차는 안 움직임):
```bash
ros2 run gap_follow gap_follow_node --ros-args \
  --params-file $T/params.yaml --params-file $T/gap_safe.yaml --params-file $T/car_first_run.yaml
```
- [ ] 로그에 `algorithm=improved ... max_speed=0.50`, `callback ... mean=?ms` (TODO: Jetson 계산 시간 기록, 50 ms 보다 훨씬 작아야 함)
- [ ] **LB 를 떼면 출발.** 상자에 닿을 것 같으면 즉시 LB → 터미널 B Ctrl+C
- [ ] 상자 1개 통과 → LB → 멈춤. 처음 2~3회는 상자 하나씩
- [ ] 관찰: 상자 옆 여유(눈대중 cm), 떨림(조향이 좌우로 흔들림, 소리), 감속 여부 → `session_log.md`
- [ ] 조향 변화량 (#5): bag 에서 `/drive` 조향의 주기당 변화. fast 에서 한도(480 °/s)에 닿던 문제 확인용
- [ ] 끝나면 터미널 B·C Ctrl+C

---

## 끝나고

- [ ] `docs/session_log.md` 에 회차 기록 (바꾼 값: VESC offset·포트, LiDAR IP·frame·방향, car_front/rear, 결과)
- [ ] 바뀐 파일 커밋·push (`vesc_team1.yaml`, `lidar_tea.yaml`, `params.yaml`, 이 체크리스트의 TODO 해결분)
  ```bash
  cd ~/f1tenth_ws/src/2026_AEL_Team1 && git add -A team1_bringup docs sim_tools/results && git commit -m "실차 1일차: <요약>" && git push
  ```
- [ ] 이슈 #5 체크박스, #6 에 실제 드라이버 설정값(주파수·점 수·각도) 기록
- [ ] bag 데스크탑으로 → `ros2 launch team1_bringup bag_replay_launch.py bag:=~/bags/safe05_0`

### TODO 모음 (현장에서 확인)
| 항목 | 지금 값 | 파일 |
|---|---|---|
| LiDAR IP / 포트 | 192.168.0.11 / 8090 (TEA 공식 기본) | `config/lidar_tea.yaml` |
| Jetson 이더넷 인터페이스·IP | eth0 / 192.168.0.100 (가정) | 0단계 nmcli |
| LiDAR frame_id | laser_frame | `lidar_tea.yaml`, launch `laser_frame:=` |
| LiDAR 방향 (reversion/inverted, yaw) | true / true / 0 | `lidar_tea.yaml`, launch `laser_yaw:=` |
| LiDAR TF z | 0.13 (바닥 기준) | launch `laser_z:=` |
| VESC 포트 | /dev/sensors/vesc (f1tenth 기본) | `config/vesc_team1.yaml` |
| 조향 영점·게인, ERPM 게인 | f1tenth 기본 0.5304 / −1.2135 / 4614 (팀 캘리브레이션 값 확인) | `config/vesc_team1.yaml` |
| 조이스틱 축·버튼 번호, device_id | axes[1] 속도, axes[2] 조향, LB=4, js0 | `config/joy_teleop_slow.yaml` |
| 차 앞·뒤 길이 | 0.446 / 0.122 (사양값 대칭 가정) | `config/params.yaml` vehicle |
| ROS_DOMAIN_ID | 0 | 터미널 |
