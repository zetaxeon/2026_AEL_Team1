# CLAUDE.md — 2026_AEL_Team1 작업 메모

F1TENTH 1조. 구간1 카메라 차선(`lane_follow` → `/drive_vision`), 구간2 LiDAR 덕트 통로·상자 회피(`gap_follow` → `/drive_lidar`),
`mode_manager` 가 둘 중 하나를 `/drive` 로 넘김. ROS2 Humble, `colcon build --symlink-install` (워크스페이스 루트에서).

## 규칙
- 브랜치 (11/25 부터 2명이 같이 씀):
  - `main` = 차에서 돌아가는 버전. **직접 작업(커밋·push) 금지**, 아래 브랜치에서 확인한 것만 합침
  - `camera/lane-follow` = 카메라 담당용 (`lane_follow`)
  - `lidar/integrate-launch` = LiDAR 담당용 (`gap_follow`, 통합 launch, 속도 상한, 문서)
  - `lidar/Seongjae` = 사용자 지정 LiDAR 주행본 보관·정리 및 개인 개선 브랜치
  - 작업 전 `git branch --show-current` 로 확인. 상대 브랜치에 커밋·push 하지 않음. 커밋은 작업 단위로 나눠서
- 시스템 패키지(apt, pip, 특히 numpy) 설치·변경 전 반드시 사람에게 확인
- 파라미터는 전부 `team1_bringup/config/*.yaml`. 실수는 소수점 표기(1.0). 바꾸면 `docs/session_log.md` 에 기록
- 실차 첫 주행 `max_speed` 1.0 이하. 실측(11/19): wheelbase 0.33, 차폭 0.31, 최대 조향 약 24°, LiDAR 뒷축 앞 0.29 m·높이 0.13 m. 
  11/25 줄자 측정은 뒷축→앞 범퍼 약 0.400 m, 뒤 범퍼 0.135 m (`params.yaml`의 시뮬 평가용 `vehicle` 설정).
- 시뮬 평가는 venv/conda 끄고 시스템 `python3` (f110_gym 이 ~/.local). 그림(`plot_traces.py`)만 `python3 -I`
- rviz 는 VS Code(snap) 터미널에서 죽음 → 일반 터미널

## LiDAR 처리 (gap_follow, 자세한 표: docs/gap_follow_sim.md 6장)
- 입력 `/scan`. 각도는 항상 angle_min·angle_increment·len(ranges) 로 계산 (인덱스 하드코딩 금지)
  - 실차 YDLiDAR TEA: 1515점, 360°(뒤 60° 사각), 0°=정면 +90°=왼쪽, 무효 점 = 0(절반 정도 — 11/16 정지 상태 관찰, 추정, 실측 전), range_min 0.15, frame `laser_frame`
  - 시뮬 f1tenth_gym: 1080점, 270°
- `algorithm: baseline` = 수업 흐름을 재구현한 기준선(수업 학생용 템플릿 기반): 버블 → 최대 gap → 가장 먼 점, 조향 = 목표 각도. 토글 무시.
  원본 = 수업 레포 `2026_lecture_ailab_wall_gap_follow` 의 `reactive_node.py`(빈칸 64곳, ~/sim_ws/src 에 clone). 일치 확인 `sim_tools/check_baseline_template.py`
- `algorithm: improved` = 1 값 정리(0·<0.15 → NaN, inf → max_range) → 2 짧은 NaN(≤5) 선형 보간 → 3 NaN 무시 중간값
  → 4 ROI safety ±120° / select ±90° → 5 적응형 끊김점(λ10°, σ0.03, bp_ref near|current) + disparity 확장(half_width, np.fmin)
  → 6 틈 = 거리 ≥ gap_threshold 연속, 실제 폭 ≥ min_gap_width, 목표 furthest|center(기본)|balanced, 틈 기준 fixed(기본)|relative, pp_steer
  → 7 조향 변화량 제한 + 속도(조향·정면·측면 거리). 틈 후보 없으면 가장 먼 방향 min_speed, 정면 < stop_dist 만 정지
- 토글(기존 이름): use_preprocess(1~4), use_disparity(5, disparity_mode fixed|adaptive), use_pp_steer(6),
  use_steer_rate_limit(7), use_speed_control(7)
- 프리셋: `gap_safe.yaml`(완주, = params.yaml), `gap_fast.yaml`(랩타임), `sim_baseline.yaml`(수업 흐름 재구현 기준선)
- 틈 기준 `gap_threshold_mode`: fixed 는 상자까지 거리 ≥ gap_threshold 면 상자 점이 틈에 포함 → center 가 상자 정면을 가리킴.
  relative = max(min, select 최대 거리 × ratio). 정적 테스트에선 해결되지만 시뮬 주행은 balanced 와 함께 0/5
  (상자 앞 틈 없음·목표가 멀어 pp 조향이 작음) → safe 기본은 center + fixed + half_width 0.20 + pp_lookahead_max 1.5 (11/22, 시뮬 b0.4 3바퀴 5/5)
- 점 누락은 패턴이 중요: 30 % burst·50 % random 0/5, 50 % grid 5/5. 실측 bag 으로 `sim_tools/scan_holes.py` 먼저
- 첫 상자 여유는 감속이 아니라 조향(pp_lookahead_max)으로만 바뀜 (docs 7-5)
- `hole_mode: bridge`(safe 기본, 11/27): NaN 구멍(≤ max_bridge 30점, 실측 최대 27) 양끝 |Δr| > 0.3 m 면 모서리로 보고 확장. 시뮬 edge 누락 0/5 → 5/5, burst 30 % 는 여전히 0/5
- 실측 차 길이(앞 0.400·뒤 0.135)로 재평가 완료 (11/28): 결과 같음, w1.0 최소 여유 4 cm (상자 옆)
- 계산부 `gap_follow/gap_follow/core.py`(순수 함수, `python3 -m pytest gap_follow -q`), 노드 `gap_follow_node.py`
  (실행 중 `ros2 param set`, `debug:=true` 면 /gap/scan_pre·scan_ext·breakpoints·target)
- pp-steer-v1 태그 = 이전 구현(토글이 수업 흐름 위에 붙던 방식), `pp_top5_3laps.csv` 재현용

## 시뮬 도구
- 맵 `sim_tools/make_track_maps.py`(공지 261119 트랙 그림 기준, 치수는 가정), 평가 `sim_tools/eval_gap_follow.py`
  (mode_manager 전환 재현, 카메라 구간은 중심선 추종), 그림 `sim_tools/plot_traces.py`
- 기본 시험 맵 `track_w1.0_b0.4`, 한계 `b0.5`. 평가 결과 요약 csv 만 커밋(`*_trace.csv` 는 gitignore)
- 실측 통로 맵 `track_c1203` (12/3 bag 코너, `bag_track_profile.py` → `make_track_maps.py --measured`, track.py PolyTrack).
  12/3 bag 실차 모델: `--steer-gain 1.23 1.23 --steer-bias -5.2 --plant-steer 17.1 24 --delay 0.1 --speed-gain 1.30` (이걸 넣어야 코너 충돌 재현)
- 12/3 bag 의 /odom 은 속도 부호·yaw 반대 → 위치는 /scan ICP (`bag_track_profile.py`)
- `~/f1tenth_gym` 은 하드웨어 팀 모터 모델(질량 5 kg, I 그대로)로 수정돼 있음 → 물리 step 0.01 이면 0.5 m/s 근처 발산. `--dt` 기본 0.005 유지 (11/27)
