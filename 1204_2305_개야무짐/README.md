# 1204_2305_개야무짐 — 주행 코드·설정 원본

`1204_2305_개야무짐` 설정으로 주행한 원본 작업공간의 소스와 실행 구성을 함께 보관한다.
설정 이름의 `2305`는 프로필 이름이며, 원본 파일의 실제 저장 시각은 23:10:37 KST다.
기준은 Jetson `~/codex_corner_ws_20261204/backups/good_before_gap_stability_20261204_2322.tgz`의
23:22 개선 전 백업이다. 이후의 후보 유지·타깃 안정화 개선본은 포함하지 않는다.

## 포함한 파일

- `src/gap_follow/`: 실제 계산부 `core.py`, ROS 노드, 패키지 정의 및 테스트.
- `src/lidar_tuning/`: 당시 사용한 조정 화면과 ROS·실행 상태 연결 코드.
- `team1_bringup/config/`: 실행 시 사용하는 전체 라이다·게이트·조이스틱·VESC 변환 설정.
- `profiles/ros/1204_2305_개야무짐.json`·`.yaml`: 같은 이름의 저장 프로필 원본과 복원 기록.
- `lidar_auto_launch.py`, `manual_launch.py`, `trial_deadman_gate.py`, `trial_deadman_logic.py`,
  `manual_drive_guard.py`, `run_lidar_auto.sh`, `run_tuning.sh`: 당시 실행 구성.
- `SOURCE_MANIFEST.json`: 백업과 파일별 SHA-256, 추가로 수집한 실행 보조 파일의 출처.

백업 안의 `src/gap_follow/gap_follow/core.py`와 당시 `install`의 `core.py`가 같은 해시임을 확인했다.
실행 스크립트가 참조하는 빌드·하드웨어 점검·녹화·정지 보조 파일 6개는 원본 작업공간에서 추가 수집했고,
그 목록을 manifest에 별도로 구분했다. 빌드 산출물·캐시·ROS bag은 포함하지 않는다.

## 설정의 범위

주행기 최고속도 4.0 m/s, 일반 감속 하한 1.0 m/s, 공통 게이트 상한 3.5 m/s,
최대 조향 명령 20°, 조향 변화 속도 110°/s, 확장 반폭 0.19 m이다.
모터 변환기의 별도 코너 속도 1.5 m/s는 `team1_bringup/config/manual_10kph_vesc.yaml`에 들어 있다.
VESC 장치 내부 설정이 아니라 ROS 변환기 설정이다.

브랜치 루트의 18° 코너 진입 개발 코드와 이 원본은 서로 다른 버전이다.
이 주행본을 확인할 때는 **이 폴더의 소스와 전체 설정을 함께** 사용한다.
`profiles`의 부분 파라미터 파일만으로 주행 당시 동작 전체를 재현할 수는 없다.

## 별도 작업공간에서 빌드

기존 ROS Humble, `~/f1tenth_ws`, `~/team1_ws`의 차량 의존 패키지가 설치된 Jetson 환경을 전제로 한다.
`COLCON_IGNORE`는 저장소 루트 빌드에서 중복 패키지를 찾지 않도록 둔 파일이다.
아래 빌드는 이 폴더 자체에서 `--base-paths src`로 패키지를 지정해 실행한다.

```bash
cd 1204_2305_개야무짐
source /opt/ros/humble/setup.bash
source ~/f1tenth_ws/install/setup.bash
source ~/team1_ws/install/setup.bash
colcon build --base-paths src --packages-select gap_follow lidar_tuning --symlink-install \
  --executor sequential --allow-overriding gap_follow
```

`run_lidar_auto.sh`는 실제 장치와 차량 제어를 시작하는 원본 실행 파일이다.
업로드 검증에서는 이 파일을 실행하지 않았으며 기존 차량 프로세스와 설정을 변경하지 않았다.
원본은 ROS domain 93 / localhost, `/corner_trial/gap_follow` 노드와 차량 장치 경로를 사용한다.
검증 결과는 `UPLOAD_VALIDATION.json`에 기록한다.

## 폴더 정리

주행 코드·전체 설정·저장 프로필·사이트·실행 파일을 이 최상위 폴더에 모았다.
저장 프로필은 `profiles/ros/`를 원본으로 사용하며 저장소 밖의 중복 파일은 제거했다.
설정 설명은 [1204_2305_개야무짐_설정.md](docs/1204_2305_개야무짐_설정.md)에 있다.
