import math

from lane_follow.pure_pursuit import pure_pursuit_steer, speed_from_steer


def test_straight_ahead_is_zero_steer():
    assert pure_pursuit_steer(1.0, 0.0, 0.33, 0.36) == 0.0


def test_left_waypoint_steers_left_and_is_clamped():
    d = pure_pursuit_steer(1.0, 0.2, 0.33, 0.36)
    assert 0 < d < 0.36
    assert pure_pursuit_steer(0.1, 1.0, 0.33, 0.36) == 0.36
    assert pure_pursuit_steer(0.1, -1.0, 0.33, 0.36) == -0.36


def test_speed_drops_with_steer():
    assert speed_from_steer(0.0, 2.0, 1.0, 0.36) == 2.0
    assert math.isclose(speed_from_steer(0.36, 2.0, 1.0, 0.36), 1.0)
