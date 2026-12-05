# AGENTS.md — 2026_AEL_Team1

브랜치 규칙은 아래와 같다 (`CLAUDE.md` 와 같은 내용, 바꾸면 둘 다 고침). 나머지 작업 규칙은 `CLAUDE.md` 를 먼저 읽고 따른다.

- 브랜치 (11/25 부터 2명이 같이 씀):
  - `main` = 차에서 돌아가는 버전. **직접 작업(커밋·push) 금지**, 아래 브랜치에서 확인한 것만 합침
  - `camera/lane-follow` = 카메라 담당용 (`lane_follow`)
  - `lidar/integrate-launch` = LiDAR 담당용 (`gap_follow`, 통합 launch, 속도 상한, 문서)
  - `lidar/Seongjae` = 사용자 지정 LiDAR 주행본 보관·정리 및 개인 개선 브랜치
  - 작업 전 `git branch --show-current` 로 확인. 상대 브랜치에 커밋·push 하지 않음. 커밋은 작업 단위로 나눠서
