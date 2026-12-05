# 코너 진입 제어기 통합 — 2026-12-04

기준은 `lidar/integrate-launch`의 `9f1e462a1bd7a576df8d5d24091bc39883894cf9`.
사용자 요청으로 별도 `codex/lidar-corner-entry-18` 브랜치에만 반영한다.
Jetson 배포·실차 실행·main 병합은 하지 않았다.

## 변경 범위

- 기존 improved FTG 계산 함수는 유지하고 `corner_entry.DriveController`로 감싼다.
  ROS 노드와 시뮬레이터가 동일한 상태 제어기를 호출한다.
- 정면 벽과 좌우 출구 차이가 여러 스캔에서 확인되면 FOLLOW → PREPARE.
  코너 반대쪽으로 최대 0.20 m 이동하되 차체와 벽 사이 여유를 고려한다.
- 지연 0.10~0.23 s와 속도 오차 배율 1.30을 고려한 진입 경로가 확보되면 TURN.
  차체 앞 0.400 m·뒤 0.135 m·폭 0.310 m와 경로 여유 0.04 m를 사용한다.
- TURN 중 라이다로 출구 정렬을 확인하면 조향을 풀고 연속 4스캔 후 FOLLOW로 돌아간다.
  명령 속도의 적분으로 추정한 회전량이 실제 운동보다 늦을 수 있어 관측을 우선한다.
- 노드 최종 조향 명령은 ±18°. 시뮬 물리 조향 한계도 ±18°로 제한한다.
  이 값은 사용자 지정 소프트웨어 한계이며 실제 서보 각도의 재측정 결과가 아니다.
- 최신 gap 1.3, 조향 변화율 180°/s, deadman 속도 상한 0.8 m/s를 유지했다.
  `corner_entry_speed: 0.35`는 코너 상태에서만 사용하는 명령 속도 상한이다.
  기존 속도 계산의 `corner_speed: 1.0`과 이름을 분리해 중복 키 덮어쓰기를 없앴다.
- 다른 채팅의 `trajectory_guard`는 포함하지 않았다. 제어기 입력은 스캔과 이전 명령이며
  시뮬 맵·정답 자세·센터라인을 코너 판단에 전달하지 않는다.

`use_corner_entry: false`로 상태 제어기를 끌 수 있다. 기존 improved 계산과
조향 변화율 제한을 사용하며, 지정한 최종 18° 제한은 유지된다.
`gap_fast.yaml`은 기존 경고대로 실차 사용 대상이 아니며 이 통합의 주행 검증 대상도 아니다.

## 검증 방법

Ubuntu VM에서 기존 Python 환경과 ROS Humble을 사용했다. 추가 패키지는 설치하지 않았다.
한 작업씩 nice 15, 수치 라이브러리 1스레드, 0.16 s 실행 / 0.08 s 휴지로 실행했다.

```bash
python -m pytest gap_follow lane_follow mode_manager team1_bringup -q

python sim_tools/quiet_run.py python sim_tools/eval_corner_entry.py \
  --controllers entry --widths .8 .9 1.0 1.2 --runs 3 --max-speed .8 \
  --out validation/integrated_nominal

python sim_tools/quiet_run.py python sim_tools/eval_corner_entry.py \
  --controllers entry --widths .8 .9 1.0 1.2 --runs 3 --max-speed .8 \
  --noise .01 --dropout .1 --speed-gain 1.3 --delay .15 \
  --out validation/integrated_stress

python sim_tools/quiet_run.py python sim_tools/eval_gap_follow.py \
  --maps track_c1203 track_w1.0_b0.4 track_w1.2_b0.4 -n 2 --laps 3 \
  --plant-steer 18 18 --delay .1 --dropout 1.0 --dropout-mode edge \
  --dropout-burst 13 --bg-dropout .15 \
  --set max_speed=.8 use_corner_entry=true --tag integrated_entry --trace --out validation
```

코스 비교는 마지막 명령의 `use_corner_entry=false`, `--tag latest_ftg`로 실행한다.
위 속도 0.8은 downstream deadman 상한의 대용이며 코너 진입 명령은 0.35 이하이다.
단독 코너 시험은 200 Hz 자전거 모델과 선분/차체 SAT 충돌 판정을 사용한다.
코스 시험은 기존 f110_gym 모터 모델과 맵 픽셀 충돌 판정을 사용한다.
두 시험 모두 실제 타이어 마찰·서보 보정·센서 반사 특성을 보증하지 않는다.

ROS 통합 확인은 `gap_follow`만 빌드한 뒤 `sim_tools/smoke_corner_node.py`로 실행한다.
ROS domain 91·localhost 전용으로 합성 스캔을 보내 설정 로딩, 바깥쪽 준비 조향,
18° 제한, 무효 스캔 시 정지를 확인한다. 차량 스택은 실행하지 않는다.

최종 결과 요약 CSV는 `sim_tools/results/corner_entry_20261204/`에 보관한다.
상세 궤적·빌드 산출물은 커밋하지 않는다.

## 결과

| 시험 | 결과 |
|---|---|
| 단위·통합 논리 테스트 | 146 passed |
| gap_follow ROS 패키지 빌드 | 성공 |
| 설치된 ROS 노드 합성 스캔 시험 | PREPARE 바깥쪽 조향 −4.40°, 명령 0.35 m/s, 무효 스캔 시 0 m/s |
| 단독 코너 일반 조건: 폭 0.8/0.9/1.0/1.2 m × 좌우 × seed 0~2 | 24/24 통과, 최소 여유 0.0562 m |
| 단독 코너 σ0.01 m·무효 점 10%·속도 배율 1.30·지연 0.15 s | 24/24 통과, 최소 여유 0.0713 m |

각 단독 코너 묶음의 폭 0.8 m 사례는 좌우 합계 6/6 통과했다.
단독 코너 시험의 실제 바퀴 각도 최대값은 모두 18° 이하이다.

| 코스, 3바퀴 × seed 0~1 | 기존 improved (코너 제어 off) | 코너 제어 on |
|---|---|---|
| track_c1203 실측 통로 | 2/2 완주, 최소 여유 0.213 m | 2/2 완주, 최소 여유 0.206 m |
| track_w1.0_b0.4 | 0/2, 상자 구간 충돌 | 0/2, 같은 상자 구간 충돌 |
| track_w1.2_b0.4 | 2/2 완주, 최소 여유 0.063 m | 2/2 완주, 최소 여유 0.063 m |

이 비교는 양쪽 모두 18°·속도 상한 0.8·gap 1.3·rate 180 조건이다.
실측 코스 평균 3바퀴 시간은 off 약 116.2 s, on 약 118.8 s로 빨라지지는 않았다.
폭 1.0 m 상자 코스 실패는 남아 있으며, 이번 코너 통합이 이 문제까지 해결했다는 뜻은 아니다.
실제 차의 비대칭 조향·바이어스를 넣은 12/3 보정 조건은 이 표의 조건과 다르다.
실차 결과로 해석하지 않는다.
