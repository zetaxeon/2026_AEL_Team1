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
