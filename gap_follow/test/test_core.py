"""gap_follow.core 단위 테스트 (ROS 불필요).

  cd 2026_AEL_Team1 && python3 -m pytest gap_follow -q
"""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from gap_follow.core import (  # noqa: E402
    GapFollowConfig, angle_window_indices, apply_bubble, compute_drive,
    disparity_extend, fill_invalid, find_best_point, find_max_gap, invalid_mask,
    limit_steer_rate, median_filter, preprocess_baseline, preprocess_robust,
    pure_pursuit_steer, speed_baseline, speed_control)

# 시뮬(f1tenth_gym) / 실차(YDLiDAR TEA) 스캔 형식
SIM = dict(n=1080, angle_min=-2.35, angle_max=2.35)
REAL = dict(n=1515, angle_min=-np.pi, angle_max=np.pi)
ALL_ON = dict(use_preprocess=True, use_disparity=True,
              use_speed_control=True, use_steer_rate_limit=True, use_pp_steer=True)


def scan_geom(n, angle_min, angle_max):
    inc = (angle_max - angle_min) / (n - 1)
    return angle_min + inc * np.arange(n), inc


def corridor_scan(n, angle_min, angle_max, width=1.0, offset=0.0, far=30.0):
    """무한 직선 통로 (차는 중심에서 offset[m] 왼쪽). 정면 방향은 far 로 막음."""
    ang, inc = scan_geom(n, angle_min, angle_max)
    left = width / 2 - offset
    right = width / 2 + offset
    with np.errstate(divide='ignore'):
        s = np.sin(ang)
        r = np.where(s > 1e-6, left / s, np.where(s < -1e-6, right / -s, far))
    return np.minimum(r, far), inc


# ── 각도/인덱스 ──

@pytest.mark.parametrize('g', [SIM, REAL])
def test_angle_window_symmetric_and_in_range(g):
    ang, inc = scan_geom(**g)
    s, e = angle_window_indices(g['n'], g['angle_min'], inc, -np.pi / 2, np.pi / 2)
    assert ang[s] >= -np.pi / 2 - 1e-9 and ang[e - 1] <= np.pi / 2 + 1e-9
    assert abs(ang[s] + ang[e - 1]) < inc
    # 스캔 범위보다 넓게 요청하면 전체로 잘림
    s, e = angle_window_indices(g['n'], g['angle_min'], inc, -10, 10)
    assert (s, e) == (0, g['n'])


# ── 전처리 ──

def test_baseline_preprocess_matches_lecture():
    r = preprocess_baseline([np.nan, np.inf, -1.0, 20.0, 1.0], 10.0, 1)
    np.testing.assert_allclose(r, [0, 10, 0, 10, 1])


def test_invalid_mask_rejects_zero_inf_nan_and_self_points():
    m = invalid_mask([0.0, np.inf, np.nan, 0.1, 0.2, 3.0], 0.15)
    assert m.tolist() == [True, True, True, True, False, False]


def test_fill_invalid_uses_nearer_neighbor_not_zero_or_far():
    r = np.array([2.0, 0.0, 0.0, 1.0, np.inf, 3.0])
    bad = invalid_mask(r, 0.15)
    out = fill_invalid(r, bad)
    np.testing.assert_allclose(out, [2.0, 1.0, 1.0, 1.0, 1.0, 3.0])
    # 가장자리 무효는 한쪽 이웃만 사용
    out = fill_invalid(np.array([0.0, 0.0, 4.0]), np.array([True, True, False]))
    np.testing.assert_allclose(out, [4.0, 4.0, 4.0])
    assert fill_invalid(np.zeros(5), np.ones(5, bool)) is None


def test_median_filter_removes_spike_keeps_length():
    x = np.array([1, 1, 1, 9, 1, 1, 1], float)
    y = median_filter(x, 5)
    assert y.shape == x.shape and y.max() == 1.0


def test_preprocess_robust_clips_roi_range_and_reports_valid_ratio():
    cfg = GapFollowConfig(use_preprocess=True, median_window=1, roi_max_range=5.0)
    out, vr = preprocess_robust(np.array([0.0, 8.0, 2.0, 0.0]), cfg)
    np.testing.assert_allclose(out, [5.0, 5.0, 2.0, 2.0])
    assert vr == 0.5


# ── 버블 / disparity / gap ──

def test_bubble_zeroes_around_closest():
    proc = np.full(101, 5.0)
    proc[50] = 1.0
    out = apply_bubble(proc, 50, 1.0, 0.45, np.deg2rad(1.0))
    k = int(np.ceil(np.rad2deg(np.arctan2(0.45, 1.0))))
    assert (out[50 - k:50 + k + 1] == 0).all() and out[50 - k - 1] == 5.0


def test_disparity_extends_near_edge_into_far_side():
    inc = np.deg2rad(0.25)
    r = np.r_[np.full(100, 1.0), np.full(100, 4.0)]   # 오른쪽(낮은 인덱스)에 가까운 벽 끝
    out = disparity_extend(r, inc, 0.25, 0.3)
    beams = int(np.ceil(np.arctan2(0.25, 1.0) / inc))
    assert (out[100:100 + beams] == 1.0).all() and out[100 + beams] == 4.0
    # 반대 방향도 대칭
    out2 = disparity_extend(r[::-1], inc, 0.25, 0.3)
    np.testing.assert_allclose(out2, out[::-1])


def test_max_gap_and_best_point():
    free = np.array([0, 1, 1, 0, 2, 2, 3, 0], float)
    assert find_max_gap(free) == (4, 7)
    assert find_best_point(4, 7, free) == 6
    assert find_max_gap(np.zeros(4)) == (0, 0)


# ── 속도 / 조향 ──

def test_speed_baseline_steps():
    c = GapFollowConfig()
    assert speed_baseline(5.0, 0.0, c) == c.straight_speed
    assert speed_baseline(5.0, np.deg2rad(15), c) == c.corner_speed
    assert speed_baseline(5.0, np.deg2rad(22), c) == c.sharp_corner_speed
    assert speed_baseline(0.5, 0.0, c) == c.sharp_corner_speed


def test_speed_control_monotonic_and_capped():
    c = GapFollowConfig(max_speed=1.0, min_speed=0.5)
    assert speed_control(10.0, 0.0, c) == 1.0
    assert speed_control(10.0, np.deg2rad(24), c) == pytest.approx(0.5)
    assert speed_control(0.1, 0.0, c) == pytest.approx(0.5)
    assert speed_control(10.0, 0.1, c) > speed_control(10.0, 0.2, c)


def test_pure_pursuit_steer_much_smaller_than_bearing_for_far_target():
    # 커브: 목표 38° 방향 3.15 m → 수업 방식은 38°(최대 24°로 잘림), pure pursuit 는 ~7.5°
    a = np.deg2rad(38.0)
    st = pure_pursuit_steer(a, 3.15, 0.33, 0.5, 5.0)
    assert np.rad2deg(st) == pytest.approx(np.rad2deg(np.arctan2(2 * 0.33 * np.sin(a), 3.15)))
    assert 5 < np.rad2deg(st) < 10
    # ld 상한: 멀어도 ld_max 로 계산 → 조향이 커짐
    assert pure_pursuit_steer(a, 3.15, 0.33, 0.5, 2.0) > st
    assert pure_pursuit_steer(-a, 3.15, 0.33, 0.5, 5.0) == pytest.approx(-st)
    assert pure_pursuit_steer(0.0, 3.0, 0.33, 0.5, 2.0) == 0.0


def test_steer_rate_limit():
    assert limit_steer_rate(0.0, 1.0, 2.0, 0.05) == pytest.approx(0.1)
    assert limit_steer_rate(0.0, -0.05, 2.0, 0.05) == pytest.approx(-0.05)


# ── 전체 ──

@pytest.mark.parametrize('g', [SIM, REAL])
@pytest.mark.parametrize('switches', [{}, ALL_ON])
def test_compute_drive_centered_corridor_goes_straight(g, switches):
    r, inc = corridor_scan(**g, width=1.0)
    cfg = GapFollowConfig(**switches)
    steer, speed, dbg = compute_drive(r, g['angle_min'], inc, cfg)
    assert dbg['ok'] and abs(steer) < np.deg2rad(3) and 0 < speed <= cfg.max_speed


@pytest.mark.parametrize('g', [SIM, REAL])
def test_compute_drive_steers_away_from_near_wall(g):
    # 왼쪽 벽에 붙음(offset +0.3) → 오른쪽(음수)으로
    r, inc = corridor_scan(**g, width=1.0, offset=0.3)
    steer, _, _ = compute_drive(r, g['angle_min'], inc, GapFollowConfig(**ALL_ON))
    assert steer < 0


@pytest.mark.parametrize('g', [SIM, REAL])
def test_compute_drive_survives_half_zero_points(g):
    """실차처럼 점 절반이 0이어도 0을 장애물로 보지 않고 직진."""
    r, inc = corridor_scan(**g, width=1.0)
    rng = np.random.default_rng(0)
    r = r.copy()
    r[rng.random(r.size) < 0.5] = 0.0
    steer, speed, dbg = compute_drive(r, g['angle_min'], inc, GapFollowConfig(**ALL_ON))
    assert dbg['ok'] and abs(steer) < np.deg2rad(5) and speed > 0
    assert 0.3 < dbg['valid_ratio'] < 0.7


def test_compute_drive_all_invalid_stops():
    steer, speed, dbg = compute_drive(np.zeros(1515), -np.pi, 2 * np.pi / 1514,
                                      GapFollowConfig(**ALL_ON))
    assert speed == 0.0 and not dbg['ok']
