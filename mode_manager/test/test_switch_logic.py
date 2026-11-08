import math

from mode_manager.switch_logic import SectionSwitcher, sector_min, VISION, LIDAR


def test_enters_lidar_after_n_wall_scans():
    s = SectionSwitcher(wall_dist_thresh=0.8, enter_count=3, exit_count=5)
    assert s.update(0.5, 0.5) == VISION
    assert s.update(0.5, 0.5) == VISION
    assert s.update(0.5, 0.5) == LIDAR


def test_single_noisy_scan_does_not_switch():
    s = SectionSwitcher(enter_count=3)
    s.update(0.5, 0.5)
    s.update(0.5, 0.5)
    s.update(5.0, 0.5)          # 한쪽 벽 놓침 → 카운트 리셋
    assert s.update(0.5, 0.5) == VISION


def test_returns_to_vision_and_latch_option():
    s = SectionSwitcher(enter_count=1, exit_count=2)
    s.update(0.5, 0.5)
    s.update(3.0, 3.0)
    assert s.update(3.0, 3.0) == VISION

    latched = SectionSwitcher(enter_count=1, exit_count=2, allow_return=False)
    latched.update(0.5, 0.5)
    for _ in range(10):
        latched.update(3.0, 3.0)
    assert latched.mode == LIDAR


def test_sector_min_picks_side_and_ignores_invalid():
    # -180°..180° 1° 간격 가짜 스캔: 좌측(+90°) 근처만 0.4 m, 나머지 5 m
    ranges = [5.0] * 361
    angle_min = math.radians(-180)
    inc = math.radians(1)
    ranges[180 + 92] = 0.4
    ranges[180 + 88] = float('inf')
    ranges[180 + 89] = 0.0          # range_min 미만 → 무시
    assert sector_min(ranges, angle_min, inc, 90, 10) == 0.4
    assert sector_min(ranges, angle_min, inc, -90, 10) == 5.0
