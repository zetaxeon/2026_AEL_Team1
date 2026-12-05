# 1205 2단계 경로 예측 — 별도 실차 테스트본

밤새 오프라인 비교에서 선정한 `trajectory_multistage.py`(SHA `388e980...`)에 실차 입출력 어댑터를 추가한 버전이다. **GitHub에 보관한 테스트본이며 젯슨에 설치하거나 주행시키지 않았다.** 기존 `1204_2305_개야무짐`, `최신_수정본`, 루트 통합 코드는 변경하지 않는다.

가장 넓은 틈의 중앙만 고르는 대신, 명목20도 안의 회피·복귀 조향 조합을3m까지 예측하고 전처리 라이다 점과 차체 사각형을 비교한다. 유효 후보 사이에서 이전 선택에 가점을 주며, 유효 경로가 없으면 정지를 요구한다. 선정 알고리즘5파일의 원본 바이트는 `FROZEN_PLANNER.json`으로 검사한다. 뒤에 실험한4응답모델·경계보존필터·모드전환·정지복구를 섞은 버전은 아니다.

## Jetson에서 별도 경로로 받기

이 저장소는 비공개이므로 기존 GitHub 접근 권한이 필요하다. 현재 차량 코드의 체크아웃을 전환하지 않고 새 경로에 받는다.

```bash
git clone --single-branch --branch lidar/Seongjae-multistage-20261205 \
  https://github.com/zetaxeon/2026_AEL_Team1.git ~/ael_multistage_test
cd ~/ael_multistage_test/1205_2단계_경로예측
bash build_trial.sh
bash run_lidar_auto.sh
```

기존 ROS2 Humble, `~/f1tenth_ws/install/setup.bash`, `~/team1_ws/install/setup.bash`, YDLiDAR·VESC·ackermann_mux·joy 패키지를 사용한다. 이 폴더가 드라이버나 시스템 패키지를 설치하지 않는다. 빌드는 이 폴더의 `src/gap_follow`만 대상으로 하며 기존 워크스페이스의 파일을 덮어쓰지 않는다. 다른 주행기가 하드웨어를 사용하고 있으면 새 실행이 거부되고 기존 프로세스는 그대로 둔다.

처음 실행은 저장소 지침대로 **자율 명령 상한1.0m/s**다. 처음에는 LB/RB를 놓은 상태를 한번 받아야 하고, **RB를 누르는 동안 자율**, **LB를 누르면 수동 우선**이다. RB를 떼면 정지한다. 수동 조작은 기존20도·전진약10km/h 설정을 유지했다. 다른 주행본과 동시에 실행하지 않는다.

비교 실험에 사용한 속도 제한으로 실행할 때는 다음 옵션을 사용한다. 실제 도달 속도나 실차 안전성이 검증됐다는 뜻은 아니다.

```bash
bash run_lidar_auto.sh --benchmark
```

| 프로필 | 자율 공통 명령 상한 | 코너 명령 상한 |
|---|---:|---:|
| 기본 `first_drive` |1.0m/s|1.0m/s|
| `--benchmark` |3.5m/s|1.8m/s|

두 프로필 모두 최대조향20도, 조향 명령 변화율110도/초, 상승 속도 명령 램프0.3m/s²다. 코너 제한은 서보 명령에서 추정한 각도3도 초과에서 진입하고2도 이하0.2초 후 해제한다. 정지·감속 요구는 상승 램프에 지연시키지 않는다. 실제 제동은 외부 드라이버와 차량에 달려 있다.

## 실차 연결에서 추가한 부분

- 입력: `/scan`, `/odom`, `/commands/servo/position`, `/joy`. 출력: `/drive_auto` → 기존 RB gate → mux → VESC. 카메라를 쓰지 않는다.
- 속도 추정: `abs(odom.linear.x) × speed_feedback_scale`. 기본1.3은 보관된 스캔 정합/odom 비교에서 얻은 가정이며 실측 정답이 아니다. 이미 보정한 odom을 사용하면 재조정해야 한다.
- 조향 추정: `(servo_command - 0.4419) / -1.2135`. **실제 바퀴 각도 센서가 아니라 VESC로 보내는 서보 명령의 역변환**이다. 하드웨어 보정이 다르면 YAML의 gain/offset도 함께 맞춰야 한다.
- 스캔·속도·서보 명령·조이스틱이0.3초보다 오래되거나, 입력이 비정상·조향 추정이 범위를 벗어나면 정지한다. 스캔 수신 시각뿐 아니라 ROS header의 운송 지연도 검사한다.
- 파라미터를 바꾸면 일단 정지하고 RB를 놓았다 다시 눌러야 한다. 노드 자체의 속도 제한과 RB gate 양쪽 제한이 적용된다.

```bash
# 상태/정지 이유, 선택 경로의 남은 거리 확인
ros2 topic echo /corner_trial/multistage_trial/multistage_status
```

상태의 `no_odom`, `no_servo_command`, `*_stale_or_invalid`, `scan_transport_stale`는 피드백을 기다리며 정지한 상태다. `no_feasible_arc`는 계획기가 현재 통과 가능한 후보를 찾지 못했다는 뜻이다. 추정값이 없는 상태에서 임의로 움직이는 fallback은 없다.

## 중단과 기록

RB 해제 또는 LB 수동 전환이 가능하다. 다른 터미널에서 이 테스트본의 명령 체인을 정지시킨 뒤 실행 터미널의 Ctrl+C로 종료할 수도 있다.

```bash
cd ~/ael_multistage_test/1205_2단계_경로예측
bash stop_trial_drive.sh
```

정지 스크립트는 이 폴더의 수동 guard가 실행 중인 경우에만 명령을 보낸다. 실행하지 않은 폴더에서 호출하면 기존 주행기에 정지 명령을 보내지 않는다.

`bags/drive_날짜_시간/`에 스캔·지령·속도/서보 명령·odom·조이스틱·판단 상태·파라미터 이벤트를 자동 기록한다. 기록기가 실패하면3초 뒤 새 경로로 재시작한다. bag과 실행 로그는 Git에서 제외한다. 기존 사이트의 실행 버전 선택이나 현재 파라미터는 변경하지 않았다.

## 기존 사이트에서 선택하기 위한 준비

[site_integration](site_integration/README.md)에 별도 사이트 코드와 `prepare_site.sh`를 추가했다. 기존4개 주행본과 현재 선택을 보존하면서 새 버전을 등록하고, 선택에 따라 대상 ROS 노드와 설정 화면을 바꾸는 구성이다. **젯슨이 꺼져 있어 실제 설치·빌드·사이트 반영은 대기 중**이다. GitHub의 `DRIVING_VERSIONS.json`에 등록된 것만으로 장치의 사이트에 자동 추가되지는 않는다.

젯슨이 켜진 뒤 실제 사이트 경로와 실행 상태를 확인하고 준비 스크립트를 사용한다. 이 스크립트도 기존 주행기가 하드웨어를 사용 중이면 중단하며 기존 파일을 덮어쓰지 않는다. 기본 선택을 새 버전으로 자동 전환하지 않고 주행기도 시작하지 않는다.

## 설정과 검증

실행 파라미터는 `team1_bringup/config/multistage_drive.yaml`, RB gate는 `first_drive_deadman.yaml`/`benchmark_deadman.yaml`, 드라이버 보정은 `manual_10kph_vesc.yaml`에 있다. VESC odom의 wheelbase는0.33m다. 알고리즘 여유0.035m는 장애물 확장 반폭0.19m와 다른 값이다.

```bash
python3 verify_frozen_sources.py
python3 -m unittest discover -s tests -v
```

Mac에서 frozen source 검사·기록된1515빔24스캔의 계획기 출력 일치·23개 어댑터/노드 계약 검사를 확인했다. 노드 검사는 ROS API 모형을 사용했으며 **실제 ROS2 colcon 빌드, DDS 통신, 젯슨 실행과 실차 주행은 아직 수행하지 않았다.** Ubuntu VM이 꺼져 있어 이 환경에서는 ROS 런타임 확인을 하지 못했다. Python 시스템 패키지를 새로 설치하지 않았다.

기존 시뮬레이션의64조건61통과·2접촉·1이탈은 frozen 계획기의 결과다. 새 실차 어댑터와 속도·조향 추정 오차까지 포함한 실제 성능을 뜻하지 않는다. 자세한 수치와 남은 위험은 [SIMULATION_REPORT.md](SIMULATION_REPORT.md), 검증 범위는 `validation/OFFLINE_CHECKS.json`을 참고한다.
