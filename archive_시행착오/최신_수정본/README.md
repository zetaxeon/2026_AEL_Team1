# 최신 수정본 — 틈 선택 안정화

[`1204_2305_개야무짐`](../1204_2305_개야무짐/README.md)을 바탕으로 맥에서 개선한 별도 버전이다.
**로컬 테스트와 저장 스캔 재계산을 통과했지만, 이 최신 상태의 실차 주행은 미검증이다.**
기존 통합 버전의 18° 코너 진입 제어기를 합친 버전은 아니다.
기준 주행본을 보존하기 위해 변경은 이 폴더 안에 분리했다.

## 추가된 동작

- 통과 가능한 기존 틈을 추적하고, 다른 틈이 **1.35배 이상 넓은 상태로 0.20초** 이어지면 전환한다.
- 현재 틈 안의 목표점을 시간상수 **0.25초**로 이동시킨다. 기존 경로가 사라지면 새 유효 틈을 고른다.
- 이전 방향에도 충분한 후보가 있을 때만 **15° 이내의 작은 반전**에 **0.30초** 확인 시간을 둔다.
- 목표가 **±6° 안에 연속 0.30초** 머물면 `turn_sign`과 반전 대기를 해제한다.
- 웹의 고급 조정에 안정화 켜기/끄기 및 관련 수치 6개를 추가했다. bool 타입도 그대로 저장한다.

직진에서도 목표가 계속 ±6° 밖으로 흔들리면 방향 기억이 남을 수 있다.
현재 통로 형상으로 회전 필요성을 판단해 기억을 해제하는 추가 방식은 아직 구현하지 않았다.
지금 코드는 위의 연속 중립 시간 조건이다.

## 설정과 파일

| 역할 | 파일 |
|---|---|
| 틈 선택/목표점 상태 | `src/gap_follow/gap_follow/gap_stability.py` |
| 계산/ROS 노드 | `src/gap_follow/gap_follow/core.py`, `gap_follow_node.py` |
| 다음 실행의 알고리즘 설정 | `team1_bringup/config/corner_drive.yaml` |
| 자율 공통 상한 | `team1_bringup/config/corner_deadman.yaml` |
| 모터 변환기 코너 상한 | `team1_bringup/config/manual_10kph_vesc.yaml` |
| 웹 스키마/ROS 연결 | `src/lidar_tuning/lidar_tuning/` |
| 맥 오프라인 설정 | `local_data/settings.json` |
| 출처/검증 기록 | `SOURCE_MANIFEST.json`, `VALIDATION.json`, `evidence/` |

기준값은 최고속도 **4.0m/s**, 감속 하한 **1.0m/s**, 공통 상한 **3.5m/s**,
조향 명령 **20°**, 조향 변화율 **110°/s**, 코너 한계속도 **1.5m/s**다.
설정 상한이 실제 도달 속도 또는 안전하게 검증된 속도라는 뜻은 아니다.
VESC 하드웨어 내부 설정은 변경하지 않았다.

## Jetson에서 빌드/실행

기존 ROS Humble, `~/f1tenth_ws`, `~/team1_ws`와 차량 의존 패키지가 필요하다.
특히 공통 `ackermann_to_vesc_node`의 코너 제한 구현은 외부 `f1tenth_ws`에 있으며
이 폴더가 그 드라이버나 VESC 펌웨어를 설치하는 것은 아니다.

```bash
cd 최신_수정본
bash build_trial.sh
bash run_tuning.sh
```

`run_tuning.sh`는 사이트 서버를 `127.0.0.1:8765`에서 실행한다.
사이트에서 주행기를 켜거나 `bash run_lidar_auto.sh`를 실행하면 실제 장치/기록이 시작된다.
RB는 자율주행, LB는 수동조작이다. 다른 주행본과 동시에 켜지 않는다.
`COLCON_IGNORE`와 `--base-paths src`로 버전 간 중복 빌드를 피한다.

## 맥에서 오프라인 설정 편집

```bash
cd 최신_수정본
/usr/bin/python3 offline_console.py
```

`http://127.0.0.1:8766/`로 접속한다. `Open_Local_Console.command`로도 실행할 수 있다.
로컬 화면은 `local_data/settings.json`만 저장하며 실행용 ROS YAML이나 젯슨에 자동 적용하지 않는다.
현재 로컬 전용 화면과 달리 이 패키지의 기본 정적 페이지는 ROS 콘솔도 함께 사용할 수 있는 문구를 쓴다.
실제 적용 범위는 화면의 연결 모드와 안내 문구로 확인한다.

## 동일 bag 비교 결과

대상은 `drive_20261204_231702_030798`, 마지막 자율주행 23:17:58~23:18:09.8 KST다.
당시 감속 하한은 이벤트 적용 후 **1.1m/s**였다. 다음 실행 YAML의 **1.0m/s**와 구분한다.

| 지표 | 원본 | 안정화 V1 | 반전 억제 V2 |
|---|---:|---:|---:|
| 전체 236프레임 반전(±3° 기준) | 8 | 8 | 6 |
| 문제 구간 56프레임 반전 | 3 | 5 | 3 |
| 문제 구간 조향 누적 변화량 | 158.58° | 114.28° | 102.22° |
| 문제 구간 조향 RMS | 11.46° | 8.89° | 9.63° |

직진 기억 해제 수정 후 동일 bag 수치는 V2와 같았다. 직진 후 반대쪽 작은 회피는 별도 회귀 테스트로 확인했다.
RMS는 V1보다 증가했으며 문제 구간 반전은 원본보다 줄어든 것은 아니다.
이 비교는 **같은 센서 입력의 재계산**이다. 실제 차가 바뀐 경로로 달릴 때의 충돌/완주를 검증하지 못한다.
그래프와 원본 수치는 [`evidence/`](evidence/)에 보관한다. 대용량 bag/추출 스캔은 업로드하지 않는다.

원래 주행본의 저장 프로필과 설명은 출처 참고용으로 유지했다.
그 부분 프로필만 적용해서 최신 안정화 동작 전체를 재현할 수는 없다.


## Battery panel

The tuning page now shows VESC voltage and an approximate 3S/5250mAh charge indicator. While the vehicle runtime is running it uses /sensors/core automatically; while stopped, the voltage-read button sends only COMM_GET_VALUES(4). Stale readings are marked and the current percent is hidden. The full reference is the user-confirmed VESC reading of 12.7V. This is a voltage index, not measured remaining capacity or a driving-time estimate. The battery-only UI feature was deployed to the existing Jetson site; the latest driving algorithm in this folder was not redeployed as part of this change.
