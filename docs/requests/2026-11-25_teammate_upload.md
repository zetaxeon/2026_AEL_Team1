# 업로드 요청 — 2026-11-25 실차 자료 (동기 컴퓨터 → GitHub)

동기의 Codex 가 읽고 실행하는 목록. 요청: LiDAR 담당. 대상은 **동기 컴퓨터에 있는 파일**이다.
Jetson 은 꺼져 있다. 접속하거나 켜려고 하지 말고, 차·ROS 노드도 실행하지 않는다.

## 진행 방법

- 항목을 끝내면 `[ ]` → `[x]` 로 바꾸고, 바로 아래 `결과:` 에 적는다: 커밋 해시 / `Jetson에만 있음` / `없음` / `사람 확인 필요`
- 이 파일은 두 브랜치에 똑같이 있다. **지금 브랜치에 해당하는 절만** 고친다 (A = `lidar/field-notes-2026-11-25`, B = `camera/lane-follow`). 공통 확인은 절마다 있다
- 파일을 못 찾으면 새로 만들거나 추측해서 채우지 않는다. 글로 적는 항목은 작업 기록에 있는 사실만 적고, 없으면 동기에게 물어보고, 그래도 모르면 `사람 확인 필요`
- 커밋은 작업 단위로 나눈다. 결과에 적을 해시는 파일을 올린 커밋의 해시 (체크 표시는 그다음 커밋)
- `main`, `lidar/integrate-launch` 에는 커밋·push 하지 않는다. force push 하지 않는다. push 가 거절되면 멈추고 사람에게 알린다
- 커밋 안 한 수정·stash 는 지우거나 되돌리지 않는다

## 올리지 말 것

- bag (`*.db3`, `*.mcap`, bag 의 `metadata.yaml`), 영상·사진, 5 MB 넘는 로그
- 비밀번호, SSH 키, 토큰, GitHub·Codex 로그인 정보, Codex 설정 폴더, 대화 기록 전체
- 빌드 결과 (`build/`, `install/`, `log/`, `__pycache__/`)

**bag·영상이 보이면 멈추고 사람에게 알린다** (파일 이름·크기만. 드라이브나 USB 로 따로 전달). 이미 커밋했는데 push 전이라면 push 하지 말고 알린다.
`git add -A`, `git add .` 는 쓰지 않고 파일을 하나씩 지정한다.

---

## A. 브랜치 `lidar/field-notes-2026-11-25`

**시작 전**
- [ ] A0. `git branch --show-current` 가 `lidar/field-notes-2026-11-25` 인지, `git status -sb`, `git stash list` 확인
  - 결과:

**파일 올리기** (놓을 곳: `sim_tools/field_2026-11-25/`, 설정은 그 아래 `config/`. 실제 설정 파일 `team1_bringup/config/` 는 고치지 않음)
- [ ] A1. 커밋 안 한 수정·stash 중 오늘 실차 작업에 해당하는 것 (다른 작업이면 올리지 말고 목록만)
  - 결과:
- [ ] A2. 누락 보정 코드: `replay_cases.py` (`analyze_trial_gap`)
  - 결과:
- [ ] A3. 누락 보정 코드: `obstacle_preflight.py`
  - 결과:
- [ ] A4. 누락 보정 코드: `jetson-straight-trial.py` (장애물 시험 경로)
  - 결과:
- [ ] A5. 시험 스크립트: `vesc-watchdog-check.py`, `joy-axis-observer.py`, `manual-observer.py`
  - 결과:
- [ ] A6. LiDAR 설정: `tea-intensity16.yaml`
  - 결과:
- [ ] A7. VESC 설정: 서보 중립 `0.4419` 가 들어간 yaml
  - 결과:
- [ ] A8. 작은 분석 결과: `summary.csv` 등 (있으면)
  - 결과:

**보고서에 적기** (`docs/lidar_field_report_2026-11-25.md` 에 추가)
- [ ] A9. 마지막 재시험: 차가 움직였는지, 어떻게 멈췄는지, 통과했는지
  - 결과:
- [ ] A10. LB + 스틱 중립으로 바퀴가 멈추는지 확인했는지
  - 결과:
- [ ] A11. d 시험(데드맨 프로세스 정지) `PASS: motor stopped ... s` 의 시간
  - 결과:
- [ ] A12. 상자 거리를 잰 기준점(LiDAR 창 / 앞 범퍼), 덕트 안쪽 폭, 배치
  - 결과:
- [ ] A13. 시도했지만 안 된 설정과 이유
  - 결과:

**파일 없이 목록만** (이름·크기·위치)
- [ ] A14. 동기 컴퓨터에 있는 15:17 이후 LiDAR bag (`lidar_face_*`, `lidar_curve_*`, `lidar_single_*`) 과 조향·직진·상자 시험 영상
  - 결과:

**push 전 확인**
- [ ] A15. `git status` 와 `git diff --cached --stat` 로 올라갈 파일 목록 확인: 위 "올리지 말 것" 이 없고, 비밀번호·키·토큰 글자가 없음
  - 결과:
- [ ] A16. `git push origin lidar/field-notes-2026-11-25` 완료
  - 결과:

---

## B. 브랜치 `camera/lane-follow`

**시작 전**
- [ ] B0. `git branch --show-current` 가 `camera/lane-follow` 인지, `git status -sb`, `git stash list` 확인
  - 결과:

**파일 올리기**
- [ ] B1. 카메라 차선 인식 코드 (지금 레포 `lane_follow` 의 `find_waypoint` 는 TODO)
  - 결과:
- [ ] B2. 카메라 캘리브레이션 값 (yaml 등 글자 파일)
  - 결과:

**글로 적기** (통합 launch 인자에 필요. 이 파일의 결과에 적음)
- [ ] B3. 패키지 / 실행 파일 / 노드 이름
  - 결과:
- [ ] B4. 구독하는 영상 토픽, 발행하는 주행 토픽 (`/drive`, `/ackermann_cmd` 로 직접 발행하면 그대로 적기)
  - 결과:
- [ ] B5. 조이스틱·VESC·카메라 드라이버를 같이 켜는 launch 가 있는지
  - 결과:

**파일 없이 목록만** (이름·크기·위치)
- [ ] B6. 카메라 주행 bag (`A_ccw_slow_*`) 과 영상
  - 결과:

**push 전 확인**
- [ ] B7. `git status` 와 `git diff --cached --stat` 로 올라갈 파일 목록 확인: 위 "올리지 말 것" 이 없고, 비밀번호·키·토큰 글자가 없음
  - 결과:
- [ ] B8. `git push origin camera/lane-follow` 완료
  - 결과:
