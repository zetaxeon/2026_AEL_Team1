# wall_follow (구간2 · AILAB)

수업 레포 `ailab-hanyang/2026_lecture_ailab_wall_gap_follow` 에서 **wall_follow 패키지 내용(package.xml 포함)을 이 폴더에 그대로 복사**해서 시작.

- 수업 코드는 `/drive` 로 발행 → `team1_bringup` launch에서 `/drive_lidar` 로 리매핑됨
- 실행파일 이름 확인: `ros2 pkg executables wall_follow` → launch 인자 `lidar_pkg:=wall_follow lidar_exec:=<이름>`
- 하드코딩된 파라미터(게인, bubble 반경, 속도)는 yaml로 빼기
