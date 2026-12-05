"""deadman_logic 단위 테스트.  cd 2026_AEL_Team1 && python3 -m pytest team1_bringup -q"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from team1_bringup.deadman_logic import (HARD_MAX_SPEED, button_pressed, decide, limit_drive,  # noqa: E402
                                         sanitize_max_speed, valid_max_speed)


def test_button_pressed_and_out_of_range():
    assert button_pressed([0, 0, 0, 0, 0, 1], 5)
    assert not button_pressed([0, 0, 0, 0, 0, 0], 5)
    assert not button_pressed([1, 1], 5)          # 버튼 수가 모자라면 안 누른 것
    assert not button_pressed([1] * 8, -1)


def test_pass_only_when_pressed_and_fresh():
    assert decide(10.0, 9.9, True, 9.95) == (True, 'ok')
    assert decide(10.0, 9.9, False, 9.95) == (False, 'released')
    assert decide(10.0, None, True, 9.95) == (False, 'no_joy')
    assert decide(10.0, 9.0, True, 9.95) == (False, 'joy_stale')     # joy 노드 죽음
    assert decide(10.0, 9.65, True, 9.95) == (False, 'joy_stale')    # 기본 joy_timeout 0.3 s 초과
    assert decide(10.0, 9.75, True, 9.95) == (True, 'ok')
    assert decide(10.0, 9.9, True, None) == (False, 'no_cmd')
    assert decide(10.0, 9.9, True, 9.5) == (False, 'cmd_stale')      # gap_follow 죽음


def test_timeouts_are_parameters():
    assert decide(10.0, 9.0, True, 9.9, joy_timeout=2.0)[0]
    assert not decide(10.0, 9.9, True, 9.9, cmd_timeout=0.05)[0]


def test_limit_drive_clamps_both_directions_and_keeps_steer():
    assert limit_drive(1.5, 0.2, 0.5) == (0.5, 0.2)
    assert limit_drive(-1.5, -0.2, 0.5) == (-0.5, -0.2)
    assert limit_drive(0.3, 0.1, 0.5) == (0.3, 0.1)
    assert limit_drive(5.0, 0.0, 9.0) == (HARD_MAX_SPEED, 0.0)     # 상한 값이 잘못돼도 1.0 을 못 넘음


def test_limit_drive_stops_on_non_finite():
    nan, inf = float('nan'), float('inf')
    for v, s in ((nan, 0.1), (inf, 0.1), (-inf, 0.1), (0.3, nan), (0.3, inf)):
        assert limit_drive(v, s, 0.5) == (0.0, 0.0)
    assert limit_drive(0.3, 0.1, nan) == (0.0, 0.1)


def test_max_speed_range():
    nan = float('nan')
    assert all(valid_max_speed(v) for v in (0.0, 0.5, 1.0))
    assert not any(valid_max_speed(v) for v in (1.01, -0.1, nan, float('inf')))
    assert [sanitize_max_speed(v) for v in (0.5, 3.0, -1.0, nan)] == [0.5, 1.0, 0.0, 0.0]
