# 기존 통합

이 브랜치 루트에 있던 카메라·LiDAR·모드 전환 통합 코드를 별도 작업공간으로 보관한다.
기준 커밋은 `d4846cbbce67dc3c08f5c5d49fc9d737e34e38cf`이며, 소스와 설정은 변경하지 않았다.
파일별 출처는 `SOURCE_MANIFEST.json`에 있다. 루트 패키지는 기존 빌드 경로 호환을 위해 유지한다.

## 어떤 버전인가

- `src/gap_follow/`: improved FTG를 코너 진입 상태 제어기(`corner_entry.py`)로 감싼 버전.
- `src/lane_follow/`, `src/mode_manager/`: 카메라 차선 추종과 구간 전환.
- `src/team1_bringup/`: 차량·카메라·팀 노드 launch 및 설정.
- `use_corner_entry: true`, 최대 조향 명령 **18°**, 코너 진입 속도 **0.35m/s**.
- 일반 알고리즘 최고속도 **1.0m/s**, deadman 상한 **0.8m/s**.

이 버전의 코너 제어기 검증은 시뮬레이션/ROS 합성 스캔 시험이다.
자세한 결과와 남은 실패 사례는 [코너 진입 통합 기록](../docs/corner_entry_integration.md)에 있다.
`1204_2305_개야무짐`의 실차 주행 결과와 같은 버전으로 취급하지 않는다.

## 빌드와 실행

Jetson/Ubuntu의 기존 ROS Humble 및 `~/f1tenth_ws` 의존 패키지를 사용한다.

```bash
cd 기존_통합
bash build_trial.sh
source install/local_setup.bash
```

통합 실행의 원래 진입점은 아래와 같다. 이 명령은 실제 차량 장치를 연다.

```bash
ros2 launch team1_bringup team1_all_launch.py
```

카메라를 사용하지 않을 때는 `use_camera:=false`로 카메라 드라이버를 제외할 수 있다.
모드 기본값은 `VISION`이므로 LiDAR만 시험할 경우 `/mode_override`로 `LIDAR`를 선택해야 한다.
이 주행본에는 별도 웹 조정 콘솔이 포함되지 않는다.

`COLCON_IGNORE`는 저장소 전체 빌드에서 중복 패키지 탐색을 막는다.
이 폴더의 빌드 스크립트는 `--base-paths src`로 이 버전만 지정한다.
