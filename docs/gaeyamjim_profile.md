# 1204_2305 개야무짐 설정 보관

Jetson `~/codex_corner_ws_20261204/profiles/ros/`에 저장된 원본 JSON·YAML을 변경 없이 보관한다.
저장 시각은 JSON의 `saved_at` 기준 2026-12-04 23:10:37 KST이다.

- 설정 원본: `team1_bringup/config/1204_2305_개야무짐.yaml`
- UI 프로필 원본: `team1_bringup/config/1204_2305_개야무짐.json`
- 대상 노드: `/corner_trial/gap_follow`, 공통 게이트: `/deadman_gate`
- 주행기 최고속도 4.0 m/s, 공통 게이트 상한 3.5 m/s, 조향 명령 상한 20°, 확장 반폭 0.19 m.

두 파일은 저장된 튜닝 값이다. 함께 사용한 주행 코드와 전체 실행 설정은
[`snapshots/1204_2305_개야무짐/`](../snapshots/1204_2305_개야무짐/README.md)에 별도로 보관한다.
해당 시험 작업공간의 노드·파라미터 구조를 기준으로 저장됐으므로 기존 launch의 기본 설정을 대체하지 않는다.
기본 launch와 기존 설정은 수정하지 않았으며 이 업로드로 차량에 값을 적용하지 않는다.

복구 기록에는 별도 모터 코너 속도 1.5 m/s가 기록돼 있지만 이 JSON·YAML에는 포함되지 않는다.
