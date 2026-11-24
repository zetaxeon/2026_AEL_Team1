"""deadman_logic 단위 테스트.  cd 2026_AEL_Team1 && python3 -m pytest team1_bringup -q"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from team1_bringup.deadman_logic import button_pressed, decide  # noqa: E402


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
