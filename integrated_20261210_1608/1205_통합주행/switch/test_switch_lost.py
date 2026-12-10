import sys; from pathlib import Path; sys.path.insert(0, str(Path(__file__).resolve().parent))
from switch_logic import SectionSwitcher, VISION, LIDAR
def test_off_by_default():
    s = SectionSwitcher()
    for _ in range(20): assert s.update(5.0, 0.7, lane_lost=True) == VISION
def test_lost_with_one_wall_switches_and_holds_return():
    s = SectionSwitcher(lane_lost_wall_dist=1.0, exit_count=10)
    assert s.update(5.0, 0.7, lane_lost=False) == VISION      # tape still seen
    assert s.update(5.0, 0.7, lane_lost=True) == LIDAR        # funnel: one wall near
    for _ in range(50): assert s.update(5.0, 1.2) == LIDAR    # open funnel: no return yet
    for _ in range(3): s.update(0.6, 0.6)                     # inside duct
    for _ in range(9): assert s.update(5.0, 5.0) == LIDAR
    assert s.update(5.0, 5.0) == VISION                       # duct exit -> camera again
def test_lost_without_wall_stays():
    s = SectionSwitcher(lane_lost_wall_dist=1.0)
    for _ in range(20): assert s.update(3.0, 2.5, lane_lost=True) == VISION
def test_force_clears_hold():
    s = SectionSwitcher(lane_lost_wall_dist=1.0, exit_count=2)
    s.update(5.0, 0.7, lane_lost=True); s.force(LIDAR)
    s.update(5, 5); assert s.update(5, 5) == VISION


def test_no_return_inside_duct_without_lane():
    s = SectionSwitcher(lane_lost_wall_dist=1.0, exit_count=10, return_needs_lane=True)
    s.update(5.0, 0.7, lane_lost=True)                          # -> LIDAR at funnel
    for _ in range(5): s.update(0.6, 0.6)                       # inside duct, hold released
    for _ in range(50): assert s.update(0.85, 0.95) == LIDAR    # walls just over 0.8, no tape
    assert s.update(5.0, 5.0, lane_ok=True) == VISION           # tape back + walls gone (count already met)


def test_lane_back_releases_hold_without_duct():
    # 12/5: lane-lost switch, then car carried back onto the tape (never saw both walls) -> must return
    s = SectionSwitcher(lane_lost_wall_dist=1.0, exit_count=10, return_needs_lane=True)
    s.update(5.0, 0.7, lane_lost=True)
    for _ in range(9): assert s.update(5.0, 5.0, lane_ok=True) == LIDAR
    assert s.update(5.0, 5.0, lane_ok=True) == VISION


def test_needs_both_waits_for_duct():
    s = SectionSwitcher(lane_lost_wall_dist=1.0, lane_lost_needs_both=True, return_needs_lane=True)
    for _ in range(20): assert s.update(0.50, 4.5, lane_lost=True) == VISION   # funnel mouth: one wall only
    assert s.update(0.6, 0.7, lane_lost=True) == LIDAR                          # inside passage


def test_exit_goes_straight_then_camera():
    from switch_logic import EXIT
    s = SectionSwitcher(exit_clear_dist=1.5, exit_clear_count=3, return_needs_lane=True, initial=LIDAR)
    for _ in range(20): assert s.update(0.75, 0.8) == LIDAR          # inside duct
    s.update(3.0, 13.0); s.update(3.5, 10.0)
    assert s.update(3.4, 9.0) == EXIT                                 # 3 clear scans
    assert s.update(3.4, 9.0) == EXIT                                 # waiting for tape
    assert s.update(3.4, 9.0, lane_seen=True) == VISION


def test_exit_back_to_lidar_if_walls_return():
    from switch_logic import EXIT
    s = SectionSwitcher(exit_clear_dist=1.5, exit_clear_count=3, enter_count=5, initial=LIDAR)
    for _ in range(3): s.update(2.0, 2.0)
    assert s.mode == EXIT
    for _ in range(4): assert s.update(0.6, 0.6) == EXIT
    assert s.update(0.6, 0.6) == LIDAR


def test_corner_one_side_open_stays_lidar():
    s = SectionSwitcher(exit_clear_dist=1.5, exit_clear_count=3, initial=LIDAR, return_needs_lane=True)
    for _ in range(30): assert s.update(0.6, 2.5) == LIDAR


def test_exit_reentry_when_camera_drops_tape():
    from switch_logic import EXIT
    s = SectionSwitcher(exit_clear_dist=1.1, exit_clear_count=3, return_needs_lane=True, initial=LIDAR)
    for _ in range(3): s.update(3.0, 9.0)
    assert s.mode == EXIT
    assert s.update(3.0, 9.0, lane_seen=True) == VISION        # glimpse of tape
    assert s.update(3.0, 9.0, lane_lost=True) == EXIT          # lost again -> keep going straight
    assert s.update(3.0, 9.0, lane_seen=True) == VISION
    assert s.update(3.0, 9.0, lane_ok=True, lane_seen=True) == VISION   # tracked 1 s: exit finished
    assert s.update(3.0, 9.0, lane_lost=True) == VISION        # later losses are normal VISION behaviour


def test_exit_when_one_side_opens():
    from switch_logic import EXIT
    s = SectionSwitcher(exit_clear_dist=1.1, exit_clear_count=2, exit_open_dist=2.5, initial=LIDAR, return_needs_lane=True)
    for _ in range(20): assert s.update(0.6, 0.8) == LIDAR
    for _ in range(10): assert s.update(0.6, 1.3) == LIDAR       # duct corner bulge
    s.update(0.6, 3.05)
    assert s.update(0.6, 3.5) == EXIT


def test_approach_then_lidar_any_direction():
    from switch_logic import APPROACH
    s = SectionSwitcher(lane_lost_wall_dist=1.0, lane_lost_needs_both=True, approach_wall_dist=1.5, return_needs_lane=True)
    assert s.update(4.0, 1.2, lane_lost=True) == APPROACH        # lost in a corner, one wall near
    assert s.update(0.5, 4.0) == APPROACH                         # funnel: one side
    assert s.update(0.6, 0.7) == LIDAR                            # inside the passage


def test_approach_back_to_camera_when_tape_returns():
    from switch_logic import APPROACH
    s = SectionSwitcher(lane_lost_wall_dist=1.0, lane_lost_needs_both=True, approach_wall_dist=1.5)
    s.update(5.0, 1.3, lane_lost=True); assert s.mode == APPROACH
    assert s.update(5.0, 1.3, lane_seen=True) == VISION


def test_lost_in_open_track_stays_vision():
    s = SectionSwitcher(lane_lost_wall_dist=1.0, lane_lost_needs_both=True, approach_wall_dist=1.5)
    for _ in range(10): assert s.update(5.0, 6.0, lane_lost=True) == VISION   # camera stops by itself
