# LiDAR 파라미터 조정 화면

2026-12-04 연결본: 이 패키지는 ~/codex_corner_ws_20261204에 별도 설치했다.
실제 대상 /corner_trial/gap_follow만 노출하며, ROS domain91·localhost 웹 서버와 Mac SSH 터널을 사용한다.
주행 대기 중 /odom이 없으면 적용은 잠긴다. 새벽 작성 시점의 배포 안내는 아래에 보존했다.
현재 연결·시험 결과는 워크스페이스 루트 README.md와 docs/session_log.md를 참조한다.

최고속도·일반 감속 하한·조향 계산 거리·조향 변화 속도·전방 감속 시작 거리를
슬라이더나 숫자로 바꾸고 **변경 적용**을 누른다. 여러 항목을 한 번에 적용하고 ROS에서 다시 읽어 확인한다.
`preview_follow`에는 장애물 여유 거리·경로 예측 거리, 기존 `gap_follow`에는 장애물 확장 반폭을 표시한다.
점 누락 보간·모서리 연결·틈 판단은 고급 조정에 있다. 토픽·차량 치수·VESC 보정 값은 이 화면에서 변경하지 않는다.

## Mac에서 화면만 사용

상위 폴더의 `run_lidar_demo.command`를 실행하거나:

```bash
cd /Users/jsj/Documents/ChatGPT/자동차공학실험/lidar_preview_20261203
./run_lidar_demo.command
```

브라우저에서 <http://127.0.0.1:8765>를 연다. Python 3 외 추가 설치가 없다.
**데모 · 실차 미연결** 배지를 확인한다. 데모 값은 가상 메모리에만 적용되고 종료 시 초기화된다.
데모에서 저장한 프로필은 `~/.config/team1/lidar_tuning/demo/`에 남으며 실차 프로필과 분리된다.
종료는 실행한 터미널에서 Control+C. 포트가 사용 중이면 `--port 8766`으로 실행하고 같은 포트로 연다.

## Jetson에 내일 옮기기

이 문서 작성 시 Jetson에는 아무것도 배포하지 않았다. Wi-Fi IP와 ROS 토픽은 연결 후 확인한다.
배포 압축 파일은 `lidar_tuning_20261204.tar.gz`이며 기존 `team1_ws`를 덮어쓰지 않는 별도 작업공간용이다.
다음은 Jetson의 일반 터미널에서 실행하는 예다. 기존 차량 의존 패키지가 들어 있는 작업공간 경로를 먼저 확인한다.

```bash
mkdir -p ~/lidar_tuning_ws/src
tar -xzf ~/lidar_tuning_20261204.tar.gz -C ~/lidar_tuning_ws/src
source /opt/ros/humble/setup.bash
source ~/f1tenth_ws/install/setup.bash
source ~/team1_ws/install/setup.bash
cd ~/lidar_tuning_ws
colcon build --symlink-install --packages-select gap_follow preview_follow lidar_tuning --allow-overriding gap_follow
source install/setup.bash
```

동일한 ROS 환경·domain에서 주행기 한 개와 UI를 실행한다. 기존 주행기와 같은 이름의 노드를 중복 실행하지 않는다.
`gap_follow` 원본 소스는 변경하지 않았으며 기존 실행 노드에도 연결할 수 있다.
새 `preview_follow`의 기본 출력은 `/preview/drive`로 유지되어 기존 차량 입력과 분리된다.
실차 연결 경로를 확인하기 전에는 기본 출력으로 검사한다.

```bash
# 터미널 1: 새 주행기 검사. 기존 preview_follow가 실행 중이면 중복 실행하지 않는다.
ros2 launch preview_follow preview_follow.launch.py
# 터미널 2: 위 작업공간 setup을 source한 뒤 UI 실행
ros2 run lidar_tuning lidar_tuning_ui --odom-topic /odom --joy-topic /joy
```

Mac에서 SSH 터널을 열면 차량 쪽 웹 포트를 외부에 공개하지 않고 같은 화면을 쓸 수 있다.
아래 `<젯슨_WiFi_IP>`는 연결 후 확인한 실제 IP로 바꾼다.

```bash
ssh -N -L 8765:127.0.0.1:8765 hyu@<젯슨_WiFi_IP>
```

Mac 브라우저에서 <http://127.0.0.1:8765>를 연다. Mac 데모 서버가 실행 중이면 먼저 종료한다.
UI는 `127.0.0.1`에만 열리며 직접 차량 명령이나 조이스틱 명령을 발행하지 않는다.

## 적용과 저장의 차이

- **변경 적용**: 실행 중 노드의 허용된 파라미터만 변경한다. 다음 라이다 계산부터 반영되며 노드 재시작 시 기본 설정으로 돌아간다.
- **직전 값 복원**: 직전 변경 항목을 되돌린다. 외부에서 값이 바뀌었으면 복원을 거절한다. 변경 전후는 `changes.jsonl`에 기록한다.
- **현재값 저장**: 적용이 확인된 값을 이름 붙여 ROS YAML과 JSON으로 저장한다. 원본 설정은 덮어쓰지 않는다. 같은 이름으로 저장하면 해당 프로필이 갱신된다.
- **불러오기**: 화면의 편집 값으로만 불러온다. 적용 버튼을 눌러야 주행기에 반영된다.

실차 프로필은 Jetson의 `~/.config/team1/lidar_tuning/ros/`에 저장된다.
저장한 `preview_follow` 값을 다음 실행에도 쓰려면:

```bash
ros2 launch preview_follow preview_follow.launch.py tuning_config:=$HOME/.config/team1/lidar_tuning/ros/내설정.yaml
```

기존 `gap_follow`는 기존 launch의 설정 파일 인자로 저장 YAML을 **추가**하거나 노드 실행 시
`--ros-args --params-file <기존_전체설정.yaml> --params-file <저장한_튜닝.yaml>` 순서로 지정한다.
튜닝 YAML은 일부 항목만 담으므로 기존 전체 설정을 대체하지 않는다.
프로필은 저장 당시 노드 이름에 적용된다. 이름이나 namespace가 바뀌면 새 대상에서 다시 저장한다.

## 적용 조건과 표시

실제 ROS 모드에서는 0.75초 이내의 odometry에서 속도 절댓값이 0.03m/s 미만이어야 한다.
루트 `/deadman_gate`가 있으면 조이스틱 데이터도 최신이고 해당 RB 버튼이 해제되어야 한다.
odometry가 없거나 값이 잘못되면 적용이 차단된다. 위 토픽 이름이 다르면 실행 인자로 바꾼다.
현재 motion 검사는 odometry의 전진 속도를 사용한다. 실차 첫 확인은 차량을 안정적으로 고정하고 수행한다.

주행기 상한과 공통 deadman 상한은 따로 표시한다. 예를 들어 주행기가 0.6m/s라도 deadman이 0.5m/s면
두 상한 중 적용되는 값은 0.5m/s다. 공통 상한은 카메라 구간에도 영향을 주므로 UI에서 바꾸지 않는다.
게이트를 읽지 못하면 상한을 확인할 수 없다고 표시한다. 이 값은 실제 속도 계측값이 아니다.
기능이 꺼진 항목과 구버전의 읽기 전용 항목은 비활성화된다.

화면을 닫아도 주행기는 계속 실행된다. 차량 출발·정지는 기존 조이스틱/deadman 조작을 사용한다.

## 검증

Mac의 표준 라이브러리 테스트:

```bash
PYTHONPATH=lidar_tuning python3 -m unittest discover -s lidar_tuning/test -v
```

ROS Humble 환경의 격리 통합 검사(실차에서 실행하지 않음):

```bash
export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1
python3 preview_tools/check_tuning_ros.py
```

이 검사는 가짜 scan/odom/joy와 gate를 만들고 `/tuning_test/*`로만 주행 출력을 받는다.
묶음 적용·실제 출력 변화·잘못된 묶음 거절·고정 차량 치수 거절·RB/이동/오래된 odom 차단·복원·YAML 타입을 확인한다.
하드웨어 조향/제동, Jetson 지연과 CPU 부하는 별도 실차 확인이 필요하다.


## Battery display (2026-12-05)

- GET /api/battery works without a running controller target. Live voltage comes from /sensors/core (VescStateStamped.state.voltage_input).
- ROS readings expire after 2 seconds. The voltage and percent are hidden once stale, with the last reading shown separately.
- POST /api/battery/read, with an empty JSON object, requests only VESC COMM_GET_VALUES (4) while the vehicle runtime and external VESC driver are idle. It shares the runtime start/stop lock. It never starts the controller or sends configuration/drive commands. Manual readings expire after 30 seconds.
- Percent is a rough 3S voltage index: clip((V-10.5)/(12.7-10.5)*100). The 12.7V full reference was confirmed by the user. The 10.5V display endpoint is NOT a configured cutoff or permission to keep driving until that voltage. This is not calibrated SOC, coulomb counting or a remaining-runtime prediction.
- VESC cutoff and vehicle control parameters are unchanged.
