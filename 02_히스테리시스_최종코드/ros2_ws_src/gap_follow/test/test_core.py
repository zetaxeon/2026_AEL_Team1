"""gap_follow.core 단위 테스트 (ROS 불필요).

  cd 2026_AEL_Team1 && python3 -m pytest gap_follow -q
"""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from gap_follow.core import (  # noqa: E402
    GapFollowConfig, angle_window_indices, apply_bubble, choose_target, compute_drive,
    extend_corners, find_best_point, find_breakpoints, find_gaps, find_max_gap,
    interp_short_gaps, limit_steer_rate, nan_median_filter, preprocess_baseline,
    pure_pursuit_steer, roi_slices, sanitize, select_gap, side_margins, speed_baseline,
    speed_control)

# 시뮬(f1tenth_gym) / 실차(YDLiDAR TEA) 스캔 형식
SIM = dict(n=1080, angle_min=-2.35, angle_max=2.35)
REAL = dict(n=1515, angle_min=-np.pi, angle_max=np.pi)
GEOMS = pytest.mark.parametrize('g', [SIM, REAL], ids=['sim1080', 'tea1515'])
OFF = dict(use_preprocess=False, use_disparity=False, use_pp_steer=False,
           use_steer_rate_limit=False, use_speed_control=False)
HALF_CAR = 0.31 / 2


def scan_geom(n, angle_min, angle_max):
    inc = (angle_max - angle_min) / (n - 1)
    return angle_min + inc * np.arange(n), inc


def raycast(segments, ang, far=30.0):
    """원점 LiDAR 에서 각 각도로 선분들까지 거리 (벡터화)."""
    seg = np.asarray(segments, float)
    p, q = seg[:, :2], seg[:, 2:]
    d = np.stack([np.cos(ang), np.sin(ang)], 1)[:, None, :]          # N,1,2
    e = (q - p)[None]                                                # 1,M,2
    den = d[..., 0] * e[..., 1] - d[..., 1] * e[..., 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (p[None, :, 0] * e[..., 1] - p[None, :, 1] * e[..., 0]) / den
        u = (p[None, :, 0] * d[..., 1] - p[None, :, 1] * d[..., 0]) / den
    hit = (np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
    return np.minimum(np.where(hit, t, np.inf).min(1), far)


def corridor(width=1.0, offset=0.0, length=30.0):
    """직선 통로 (차는 중심에서 offset 만큼 왼쪽, +x 진행)."""
    l, r = width / 2 - offset, -(width / 2 + offset)
    return [(-1, l, length, l), (-1, r, length, r), (length, r, length, l)]


def box_on_wall(x0, length, y_wall, y_face):
    """벽(y_wall)에 붙은 상자: x∈[x0, x0+length], y 는 y_wall~y_face."""
    x1 = x0 + length
    return [(x0, y_wall, x0, y_face), (x0, y_face, x1, y_face), (x1, y_face, x1, y_wall)]


def make_scan(g, segments, zero_frac=0.0, seed=0, tea_blind=True):
    ang, inc = scan_geom(**g)
    r = raycast(segments, ang)
    if g is REAL:
        if tea_blind:
            r[np.abs(ang) > np.deg2rad(150)] = 0.0       # TEA 뒤 60° 사각 = 0
        if zero_frac:
            r[np.random.default_rng(seed).random(r.size) < zero_frac] = 0.0
    return r, ang, inc


# ── 각도/인덱스 ──

@GEOMS
def test_angle_window_symmetric_and_in_range(g):
    ang, inc = scan_geom(**g)
    s, e = angle_window_indices(g['n'], g['angle_min'], inc, -np.pi / 2, np.pi / 2)
    assert ang[s] >= -np.pi / 2 - 1e-9 and ang[e - 1] <= np.pi / 2 + 1e-9
    assert abs(ang[s] + ang[e - 1]) < inc
    s, e = angle_window_indices(g['n'], g['angle_min'], inc, -10, 10)
    assert (s, e) == (0, g['n'])


@GEOMS
def test_roi_safety_contains_select_and_clipped_to_sensor(g):
    ang, inc = scan_geom(**g)
    (s0, s1), (c0, c1) = roi_slices(g['n'], g['angle_min'], inc, 120, 90)
    assert np.rad2deg(ang[s0]) == pytest.approx(-120, abs=0.3)
    assert np.rad2deg(ang[s0 + c0]) == pytest.approx(-90, abs=0.3)
    assert 0 <= c0 < c1 <= s1 - s0
    (s0, s1), _ = roi_slices(g['n'], g['angle_min'], inc, 200, 90)   # 시야보다 넓으면 시야까지
    assert (s0, s1) == (0, g['n'])


# ── 1~3 전처리 ──

def test_sanitize_unknown_is_nan_far_is_max_range():
    r = sanitize([0.0, 0.1, np.nan, -np.inf, np.inf, 7.0, 5.0, 2.0], 0.15, 5.0)
    assert np.isnan(r[:4]).all()
    np.testing.assert_allclose(r[4:], [5.0, 5.0, 5.0, 2.0])
    assert sanitize([31.0], 0.15, 40.0, range_max=30.0)[0] == 40.0   # 센서 최대 초과 = 빈 공간


def test_interp_short_hole_linear_long_and_edge_holes_stay_nan():
    nan = np.nan
    r = np.array([nan, 1.0, nan, nan, nan, 2.0, 3.0] + [nan] * 6 + [4.0, nan])
    out = interp_short_gaps(r, 5)
    np.testing.assert_allclose(out[1:7], [1.0, 1.25, 1.5, 1.75, 2.0, 3.0])
    assert np.isnan(out[7:13]).all()            # 6개 구멍 > 5 → 유지
    assert np.isnan(out[0]) and np.isnan(out[-1])   # 가장자리 구멍(한쪽만 유효) 유지
    assert out[13] == 4.0


def test_nan_median_removes_spike_ignores_nan_keeps_holes():
    x = np.array([1, 1, 1, 9, 1, np.nan, 1, 1], float)
    y = nan_median_filter(x, 5)
    assert y.shape == x.shape and np.nanmax(y) == 1.0
    assert np.isnan(y[5]) and np.isfinite(y[[0, 3, 4, 6, 7]]).all()


# ── 5 끊김점 + 확장 ──

@GEOMS
def test_wall_box_corner_detected_and_extended_by_half_width(g):
    """오른쪽 벽에 붙은 상자(0.4 막음) 모서리: 모서리 검출 + 먼 쪽으로 ceil(atan(hw/r)/Δφ) 점."""
    segs = corridor(1.0) + box_on_wall(1.0, 0.4, -0.5, -0.1)
    r, ang, inc = make_scan(g, segs, tea_blind=False)
    r = sanitize(r, 0.15, 5.0)
    k = find_breakpoints(r, inc, 'adaptive', lambda_deg=10, sigma=0.03, ref='near')
    corner_ang = np.arctan2(-0.1, 1.4)                       # 상자 뒤쪽 위 모서리 (먼 쪽 = 왼쪽 방향)
    j = k[np.argmin(np.abs(ang[k] - corner_ang))]
    assert abs(ang[j] - corner_ang) < 2 * inc
    near = min(r[j], r[j + 1])
    n = int(np.ceil(np.arctan2(0.2, near) / inc))
    ext = extend_corners(r, [j], inc, 0.2)
    assert np.allclose(ext[j + 1:j + 1 + n], near) and ext[j + 1 + n] > near + 0.1
    assert np.array_equal(ext[:j + 1], r[:j + 1])           # 가까운 쪽은 그대로


def test_extend_keeps_closer_values_and_original_untouched():
    inc = np.deg2rad(0.25)
    r = np.r_[np.full(100, 1.0), np.full(100, 4.0)]
    r[110] = 0.5                                           # 확장 영역 안 더 가까운 점
    orig = r.copy()
    k = find_breakpoints(r, inc, 'fixed', threshold=0.3)
    ext = extend_corners(r, k, inc, 0.25)
    assert ext[110] == 0.5 and np.array_equal(r, orig)


@GEOMS
def test_long_nan_hole_makes_no_fake_corner(g):
    segs = corridor(1.0)
    r, ang, inc = make_scan(g, segs, tea_blind=False)
    r = sanitize(r, 0.15, 5.0)
    hole = (ang > np.deg2rad(30)) & (ang < np.deg2rad(60))
    r[hole] = np.nan
    r = interp_short_gaps(r, 5)
    k = find_breakpoints(r, inc, 'adaptive')
    near_hole = (ang[k] > np.deg2rad(25)) & (ang[k] < np.deg2rad(65))
    assert not near_hole.any()


@GEOMS
def test_adaptive_no_corners_on_plain_side_walls(g):
    """입사각이 λ 보다 큰 벽면(옆 벽 |θ|≥15°)에는 모서리가 없다. fixed 0.3 은 먼 벽에서 오검출."""
    r, ang, inc = make_scan(g, corridor(1.0), tea_blind=False)
    r = sanitize(r, 0.15, 5.0)
    roi = (np.abs(ang) >= np.deg2rad(15)) & (np.abs(ang) <= np.deg2rad(120))
    k = find_breakpoints(r, inc, 'adaptive', ref='near')
    assert not roi[k].any()
    k2 = find_breakpoints(r, inc, 'adaptive', ref='current')
    assert not roi[k2].any()


# ── 6 틈 ──

def test_gap_breaks_on_threshold_and_nan_and_real_width():
    inc = np.deg2rad(1.0)
    sel = np.array([0.5, 2, 2, 2, np.nan, 3, 3, 3, 3, 3, 3, 0.8, 4, 4], float)
    s, e, w = find_gaps(sel, inc, 1.0)
    assert list(zip(s, e)) == [(1, 4), (5, 11), (12, 14)]
    np.testing.assert_allclose(w, [3 * inc * 2, 6 * inc * 3, 2 * inc * 4])
    assert select_gap(s, e, w, 0.0) == (5, 11)
    # 점 개수는 많아도 가까워서 실제 폭이 좁은 틈은 제외
    sel2 = np.r_[np.full(40, 1.05), 0.2, np.full(15, 5.0)]
    s, e, w = find_gaps(sel2, inc, 1.0)
    np.testing.assert_allclose(w, [40 * inc * 1.05, 15 * inc * 5.0])   # 0.73 m < 1.31 m
    assert select_gap(s, e, w, 0.0) == (41, 56)
    assert select_gap(s, e, w, 1.0) == (41, 56)
    assert select_gap(s, e, w, 1.5) is None


def test_target_modes():
    sel = np.array([2, 3, 5, 5, 5, 3, 3, 3, 2], float)
    assert choose_target(0, 9, sel, 'furthest') == 3
    assert choose_target(0, 9, sel, 'center') == 4


def test_side_margins_left_right():
    pts = np.array([[1.0, 0.4], [1.0, -0.2], [3.0, 0.0]])
    left, right = side_margins(0.0, pts, 2.0)
    assert left[0] == pytest.approx(0.4) and right[0] == pytest.approx(0.2)


# ── 설계 점검: 상자 + 맞은편 벽에서 목표점 양쪽 여유 (b0.4) ──

def _target_margins(target_mode, half_width, g=SIM, box_x=1.0, thr_mode='relative'):
    """통로 1.0 m, 오른쪽 벽에 붙은 상자(0.4 막음, 남은 틈 0.6 m). 목표 방향 직선이
    상자 옆을 지날 때 (차 옆면 기준) 상자 쪽 / 벽 쪽 여유."""
    segs = corridor(1.0) + box_on_wall(box_x, 0.4, -0.5, -0.1)
    r, ang, inc = make_scan(g, segs, tea_blind=False)
    cfg = GapFollowConfig(target_mode=target_mode, half_width=half_width, use_pp_steer=False,
                          gap_threshold_mode=thr_mode)
    _, _, dbg = compute_drive(r, g['angle_min'], inc, cfg)
    a = dbg['alpha']
    y = np.tan(a) * np.array([box_x, box_x + 0.4])        # 상자 구간에서 목표선의 횡위치
    box_side = (y + 0.1).min() - HALF_CAR
    wall_side = (0.5 - y).min() - HALF_CAR
    return box_side, wall_side, dbg


@pytest.mark.parametrize('thr_mode,hw', [('fixed', 0.15), ('fixed', 0.20), ('fixed', 0.25),
                                         ('relative', 0.15), ('relative', 0.20)])
@pytest.mark.parametrize('box_x', [1.0, 1.3])
def test_balanced_target_equalizes_box_and_wall_margins(hw, box_x, thr_mode):
    """상자가 balance_lookahead(1.5 m) 안: balanced 는 상자·벽 여유가 거의 같고 둘 다 8 cm 이상
    (틈 0.6 − 차폭 0.31 → 한쪽 최대 0.145)."""
    bb, bw, dbg = _target_margins('balanced', hw, box_x=box_x, thr_mode=thr_mode)
    assert not dbg['fallback']
    assert abs(bb - bw) < 0.05 and min(bb, bw) > 0.08


@pytest.mark.parametrize('box_x', [1.0, 1.3, 1.8])
def test_center_fixed_threshold_aims_into_box_relative_does_not(box_x):
    """fixed(1.0 m): 상자까지 거리 ≥ gap_threshold 면 상자 점도 틈에 포함 → 틈이 좌우 대칭 →
    center 가 정면(상자, 여유 < 0). relative(직선에서 5 m × 0.5 = 2.5 m): 상자가 틈에서 빠져 상자 옆으로."""
    cb, _, dbg = _target_margins('center', 0.20, box_x=box_x, thr_mode='fixed')
    assert cb < 0 and abs(dbg['alpha']) < np.deg2rad(1)
    cb, cw, dbg = _target_margins('center', 0.20, box_x=box_x, thr_mode='relative')
    assert dbg['gap_threshold'] == pytest.approx(2.5) and not dbg['fallback']
    assert cb > 0.05 and cw > 0.05


@pytest.mark.parametrize('box_x', [0.7, 1.0, 1.3, 1.8])
def test_relative_with_half_width_025_falls_back_near_box(box_x):
    """알려진 상호작용: relative(2.5 m) + half_width 0.25 → 상자 옆 틈의 실제 폭(각도 × 2.5 m 이상 거리)이
    min_gap_width 0.31 미만 → 틈 후보 없음 → 가장 먼 방향 min_speed. 여유는 양쪽 모두 양수."""
    cb, cw, dbg = _target_margins('balanced', 0.25, box_x=box_x, thr_mode='relative')
    assert dbg['fallback'] and cb > 0 and cw > 0


def test_relative_threshold_floor_and_fixed():
    from gap_follow.core import gap_threshold_value
    c = GapFollowConfig(gap_threshold_mode='relative', gap_threshold_ratio=0.5, gap_threshold_min=1.0)
    assert gap_threshold_value([0.5, 5.0, np.nan], c) == 2.5
    assert gap_threshold_value([0.5, 1.6], c) == 1.0          # 커브: 하한
    assert gap_threshold_value([np.nan], c) == 1.0
    assert gap_threshold_value([5.0], GapFollowConfig(gap_threshold_mode='fixed', gap_threshold=1.2)) == 1.2


# ── 속도 / 조향 ──

def test_speed_baseline_steps():
    c = GapFollowConfig()
    assert speed_baseline(5.0, 0.0, c) == c.straight_speed
    assert speed_baseline(5.0, np.deg2rad(15), c) == c.corner_speed
    assert speed_baseline(5.0, np.deg2rad(22), c) == c.sharp_corner_speed
    assert speed_baseline(0.5, 0.0, c) == c.sharp_corner_speed


def test_speed_control_monotonic_capped_and_side_slowdown():
    c = GapFollowConfig(max_speed=1.0, min_speed=0.5, side_slow_dist=0.25)
    assert speed_control(10.0, 0.0, c) == 1.0
    assert speed_control(10.0, np.deg2rad(24), c) == pytest.approx(0.5)
    assert speed_control(0.1, 0.0, c) == pytest.approx(0.5)
    assert speed_control(10.0, 0.1, c) > speed_control(10.0, 0.2, c)
    assert speed_control(10.0, 0.0, c, side_clear=0.30) == 1.0
    assert speed_control(10.0, 0.0, c, side_clear=0.125) == pytest.approx(0.75)
    assert speed_control(10.0, 0.0, c, side_clear=0.0) == pytest.approx(0.5)


@GEOMS
def test_side_clearance_is_lidar_range_minus_half_car(g):
    r, _, inc = make_scan(g, corridor(1.0, offset=0.2), tea_blind=False)   # 왼쪽 벽 0.3 m
    _, _, dbg = compute_drive(r, g['angle_min'], inc, GapFollowConfig())
    assert dbg['side'] == pytest.approx(0.3 - HALF_CAR, abs=0.01)


def test_pure_pursuit_steer_much_smaller_than_bearing_for_far_target():
    a = np.deg2rad(38.0)
    st = pure_pursuit_steer(a, 3.15, 0.33, 0.5, 5.0)
    assert np.rad2deg(st) == pytest.approx(np.rad2deg(np.arctan2(2 * 0.33 * np.sin(a), 3.15)))
    assert 5 < np.rad2deg(st) < 10
    assert pure_pursuit_steer(a, 3.15, 0.33, 0.5, 2.0) > st
    assert pure_pursuit_steer(-a, 3.15, 0.33, 0.5, 5.0) == pytest.approx(-st)
    assert pure_pursuit_steer(0.0, 3.0, 0.33, 0.5, 2.0) == 0.0


def test_pure_pursuit_uses_rear_axle_frame():
    # LiDAR 가 뒷축 앞 0.29 m: 같은 LiDAR 기준 목표라도 뒷축에서 보면 각도가 작아져 조향이 작다
    a = np.deg2rad(30.0)
    st0 = pure_pursuit_steer(a, 1.0, 0.33, 0.5, 5.0, lidar_x=0.0)
    st1 = pure_pursuit_steer(a, 1.0, 0.33, 0.5, 5.0, lidar_x=0.29)
    x, y = np.cos(a) + 0.29, np.sin(a)
    assert st1 == pytest.approx(np.arctan2(2 * 0.33 * np.sin(np.arctan2(y, x)), np.hypot(x, y)))
    assert 0 < st1 < st0
    assert pure_pursuit_steer(0.0, 2.0, 0.33, 0.5, 5.0, lidar_x=0.29) == 0.0


def test_steer_rate_limit():
    assert limit_steer_rate(0.0, 1.0, 2.0, 0.05) == pytest.approx(0.1)
    assert limit_steer_rate(0.0, -0.05, 2.0, 0.05) == pytest.approx(-0.05)
    assert GapFollowConfig().steer_rate_limit_active
    assert not GapFollowConfig(algorithm='baseline').steer_rate_limit_active


# ── 전체 ──

def test_baseline_preprocess_matches_lecture():
    r = preprocess_baseline([np.nan, np.inf, -1.0, 20.0, 1.0], 10.0, 1)
    np.testing.assert_allclose(r, [0, 10, 0, 10, 1])


def test_bubble_and_max_gap_lecture():
    proc = np.full(101, 5.0)
    proc[50] = 1.0
    out = apply_bubble(proc, 50, 1.0, 0.45, np.deg2rad(1.0))
    k = int(np.ceil(np.rad2deg(np.arctan2(0.45, 1.0))))
    assert (out[50 - k:50 + k + 1] == 0).all() and out[50 - k - 1] == 5.0
    free = np.array([0, 1, 1, 0, 2, 2, 3, 0], float)
    assert find_max_gap(free) == (4, 7) and find_best_point(4, 7, free) == 6


@GEOMS
def test_baseline_ignores_toggles(g):
    r, _, inc = make_scan(g, corridor(1.0, offset=0.2), tea_blind=False)
    a = compute_drive(r, g['angle_min'], inc, GapFollowConfig(algorithm='baseline'))
    b = compute_drive(r, g['angle_min'], inc, GapFollowConfig(algorithm='baseline', **OFF))
    assert a[:2] == b[:2]


@GEOMS
@pytest.mark.parametrize('switches', [{}, OFF], ids=['improved', 'improved_off'])
@pytest.mark.parametrize('mode', ['furthest', 'center', 'balanced'])
def test_centered_corridor_goes_straight(g, switches, mode):
    r, _, inc = make_scan(g, corridor(1.0), tea_blind=False)
    cfg = GapFollowConfig(target_mode=mode, **switches)
    steer, speed, dbg = compute_drive(r, g['angle_min'], inc, cfg)
    assert dbg['ok'] and abs(steer) < np.deg2rad(3) and 0 < speed <= cfg.max_speed


@GEOMS
def test_steers_away_from_near_wall(g):
    r, _, inc = make_scan(g, corridor(1.0, offset=0.3), tea_blind=False)
    steer, _, _ = compute_drive(r, g['angle_min'], inc, GapFollowConfig(target_mode='balanced'))
    assert steer < 0


@GEOMS
def test_box_on_right_wall_steers_left(g):
    segs = corridor(1.0) + box_on_wall(1.0, 0.4, -0.5, -0.1)
    r, _, inc = make_scan(g, segs, zero_frac=0.5 if g is REAL else 0.0)
    # fixed 는 1 m 앞 상자를 틈에 포함(알려진 한계, 아래 test_center_fixed_*) → 여기선 relative 로 스캔 형식만 확인
    cfg = GapFollowConfig(half_width=0.20, gap_threshold_mode='relative')
    steer, speed, dbg = compute_drive(r, g['angle_min'], inc, cfg)
    assert dbg['ok'] and steer > 0 and speed > 0


def test_tea_half_zero_points_and_rear_blind():
    """실차 추정(점 절반이 0, 11/16 관찰·실측 전) + 뒤 60° 사각이어도 0을 장애물로 보지 않고 직진."""
    r, _, inc = make_scan(REAL, corridor(1.0), zero_frac=0.5)
    steer, speed, dbg = compute_drive(r, REAL['angle_min'], inc, GapFollowConfig())
    assert dbg['ok'] and abs(steer) < np.deg2rad(5) and speed > 0
    assert 0.3 < dbg['valid_ratio'] < 0.7


def test_no_gap_candidate_slow_toward_furthest_stop_only_when_front_close():
    ang, inc = scan_geom(**SIM)
    r = np.full(SIM['n'], 0.8)                         # 사방 0.8 m < gap_threshold 1.0 → 후보 없음
    r[np.abs(ang - 0.3) < 0.05] = 0.95                 # 가장 먼 방향 = 왼쪽 0.3 rad
    cfg = GapFollowConfig(use_pp_steer=False, use_disparity=False)
    steer, speed, dbg = compute_drive(r, SIM['angle_min'], inc, cfg)
    assert dbg['fallback'] and speed == cfg.min_speed and steer == pytest.approx(0.3, abs=0.06)
    r[np.abs(ang) < 0.2] = 0.3                         # 정면 < stop_dist → 정지
    _, speed, _ = compute_drive(r, SIM['angle_min'], inc, cfg)
    assert speed == 0.0


def test_all_invalid_stops():
    steer, speed, dbg = compute_drive(np.zeros(1515), -np.pi, 2 * np.pi / 1514, GapFollowConfig())
    assert speed == 0.0 and not dbg['ok']


def test_stop_without_gap_only_stops_when_no_gap_is_selected():
    ang, inc = scan_geom(**SIM)
    cfg = GapFollowConfig(stop_without_gap=True, use_disparity=False)
    _, speed, dbg = compute_drive(np.full(len(ang), 0.8), ang[0], inc, cfg)
    assert dbg['fallback'] and speed == 0.0

    ranges, _, inc = make_scan(SIM, corridor(1.0), tea_blind=False)
    _, speed, dbg = compute_drive(ranges, SIM['angle_min'], inc, cfg)
    assert dbg['ok'] and speed > 0.0


def test_scan_half_fov_blocks_rear_body_points():
    """TEA ±180°: 차 뒤쪽 부품(±150°, 0.2 m)이 잡혀도 scan_half_fov 135° 밖이라 무시."""
    r, ang, inc = make_scan(REAL, corridor(1.0), tea_blind=False)
    body = np.abs(np.abs(ang) - np.deg2rad(150)) < np.deg2rad(3)
    r2 = r.copy()
    r2[body] = 0.2
    wide = dict(safety_fov_deg=170.0)                   # 일부러 safety 를 넓힘
    a = compute_drive(r2, REAL['angle_min'], inc, GapFollowConfig(**wide))
    b = compute_drive(r, REAL['angle_min'], inc, GapFollowConfig(**wide))
    assert a[:2] == b[:2] and a[2]['side'] == pytest.approx(b[2]['side'])
    c = compute_drive(r2, REAL['angle_min'], inc, GapFollowConfig(scan_half_fov_deg=180.0, **wide))
    assert c[2]['side'] < 0.1                            # 제한을 풀면 차체 점이 측면 거리로 잡힘


def test_validate_rejects_bad_choice():
    with pytest.raises(ValueError):
        GapFollowConfig(target_mode='middle').validate()
    GapFollowConfig().validate()


# ───────────────────────── 구멍 건너 모서리 (hole_mode, 실차 TEA 모서리 누락) ─────────────────────────

from gap_follow.core import extend_corner_pairs, fill_holes_far, find_hole_edges  # noqa: E402

INC = np.deg2rad(0.25)


def _box_hole_wall(n_box=40, n_hole=8, n_wall=200, box=0.8, wall=3.6):
    """[상자 0.8 m … | NaN 구멍 | 벽 3.6 m …] — 실차 11/25 스캔처럼 모서리 먼 쪽이 연속 누락."""
    return np.r_[np.full(n_box, box), np.full(n_hole, np.nan), np.full(n_wall, wall)]


def test_neighbor_breakpoints_miss_corner_behind_hole():
    r = _box_hole_wall()
    assert find_breakpoints(r, INC).size == 0            # 이웃 쌍이 전부 NaN 을 끼고 있음


def test_hole_edges_find_corner_across_hole():
    r = _box_hole_wall()
    i, j = find_hole_edges(r, max_bridge=20)
    assert list(i) == [39] and list(j) == [48]


def test_hole_edges_respect_max_bridge_and_flat_walls():
    assert find_hole_edges(_box_hole_wall(n_hole=25), max_bridge=20)[0].size == 0
    flat = np.r_[np.full(40, 2.0), np.full(8, np.nan), np.full(40, 2.0)]   # 벽 중간 구멍 ≠ 모서리
    assert find_hole_edges(flat, max_bridge=20)[0].size == 0


def test_extend_pairs_matches_extend_corners_for_neighbors():
    r = np.r_[np.full(50, 0.8), np.full(80, 3.0), np.full(50, 1.0)]
    k = find_breakpoints(r, INC)
    assert np.array_equal(extend_corner_pairs(r, k, k + 1, INC, 0.2), extend_corners(r, k, INC, 0.2))


def test_bridge_extension_covers_past_hole():
    r = _box_hole_wall()
    i, j = find_hole_edges(r, max_bridge=20)
    ext = extend_corner_pairs(r, i, j, INC, 0.2)
    beams = int(np.ceil(np.arctan2(0.2, 0.8) / INC))           # 약 57 점 > 구멍 8 점
    assert np.allclose(ext[40:40 + beams], 0.8)                # 구멍 + 그 너머 벽까지 상자 거리로 덮음
    assert ext[40 + beams] == pytest.approx(3.6)


def test_bridge_fill_frees_hole_longer_than_extension():
    """먼 상자(2.0 m): 확장 폭 23 점 < 구멍 30 점. bridge 는 남은 구멍을 모름(막힘)으로, bridge_fill 은 벽 거리로."""
    r = _box_hole_wall(box=2.0, n_hole=30)
    i, j = find_hole_edges(r, max_bridge=40)
    assert list(i) == [39] and list(j) == [70]
    beams = int(np.ceil(np.arctan2(0.2, 2.0) / INC))
    bridged = extend_corner_pairs(r, i, j, INC, 0.2)
    filled = extend_corner_pairs(fill_holes_far(r, i, j), i, j, INC, 0.2)
    assert np.allclose(bridged[40:40 + beams], 2.0) and np.allclose(filled[40:40 + beams], 2.0)
    assert np.isnan(bridged[40 + beams:70]).all()              # 확장 너머 구멍은 그대로 모름
    assert np.allclose(filled[40 + beams:70], 3.6)             # 먼 쪽(벽) 값 = 빈 공간


def _drive_box_corner(hole_mode, n_hole=10):
    """정면 왼쪽에 상자(0.8 m), 그 오른쪽 모서리 먼 쪽이 연속 누락된 장면. 목표 각도 반환."""
    n, amin, amax = SIM['n'], SIM['angle_min'], SIM['angle_max']
    inc = (amax - amin) / (n - 1)
    ang = amin + inc * np.arange(n)
    r = np.full(n, 4.0)
    box = (ang > np.deg2rad(2)) & (ang < np.deg2rad(40))
    r[box] = 0.8
    edge = int(np.flatnonzero(box)[0])                         # 상자 오른쪽 끝 (각도 작은 쪽)
    r[edge - n_hole:edge] = 0.0                                 # 모서리 먼 쪽 연속 누락
    cfg = GapFollowConfig(hole_mode=hole_mode, use_steer_rate_limit=False).validate()
    _, _, dbg = compute_drive(r, amin, inc, cfg)
    return dbg['alpha'], np.rad2deg(ang[edge])


def test_compute_drive_bridge_keeps_target_away_from_hidden_corner():
    a_none, corner = _drive_box_corner('none')
    a_bridge, _ = _drive_box_corner('bridge')
    a_fill, _ = _drive_box_corner('bridge_fill')
    # 확장으로 상자 모서리에서 목표가 더 멀어진다 (오른쪽 = 각도 감소)
    assert np.rad2deg(a_bridge) <= np.rad2deg(a_none) + 1e-9
    assert np.rad2deg(a_fill) <= corner


def test_hole_mode_validated():
    with pytest.raises(ValueError):
        GapFollowConfig(hole_mode='magic').validate()


# ── 6 use_front_block (12/3 실차 왼쪽 90° 코너) ──

def left_corner(front=1.3, half=0.65, exit_w=1.0):
    """+x 진행 통로(폭 2·half)가 front [m] 앞 벽에서 왼쪽(+y)으로 꺾임. 출구 통로 폭 exit_w."""
    x_in = front - exit_w                       # 안쪽 모서리 x
    return [(-1, -half, front, -half),          # 오른쪽 벽 → 정면 벽 모서리
            (front, -half, front, 6.0),         # 정면 벽 (출구 통로 바깥 벽으로 이어짐)
            (-1, half, x_in, half),             # 왼쪽 벽 → 안쪽 모서리
            (x_in, half, x_in, 6.0)]            # 출구 통로 안쪽 벽


@GEOMS
def test_front_block_turns_earlier_only_when_front_is_close(g):
    r, ang, inc = make_scan(g, left_corner(front=1.3), tea_blind=False)
    amin = g['angle_min']
    base = dict(use_steer_rate_limit=False)
    _, _, off = compute_drive(r, amin, inc, GapFollowConfig(**base).validate())
    _, _, on = compute_drive(r, amin, inc, GapFollowConfig(use_front_block=True, **base).validate())
    assert not off['front_block'] and on['front_block']
    # 끄면 1 m 너머 정면 벽이 틈에 들어가 목표가 정면 쪽, 켜면 출구(왼쪽) 쪽
    assert np.rad2deg(off['alpha']) < 40.0
    assert np.rad2deg(on['alpha']) > np.rad2deg(off['alpha']) + 10.0
    # 정면이 front_block_dist 보다 멀면 동작 안 함 → 결과 같음
    r2, _, _ = make_scan(g, left_corner(front=3.0), tea_blind=False)
    _, _, off2 = compute_drive(r2, amin, inc, GapFollowConfig(**base).validate())
    _, _, on2 = compute_drive(r2, amin, inc, GapFollowConfig(use_front_block=True, **base).validate())
    assert not on2['front_block']
    assert on2['alpha'] == off2['alpha']


@GEOMS
def test_front_block_ignores_oblique_wall_in_curve(g):
    """반원 커브 바깥 벽처럼 비스듬한 정면 벽(가까워도)에는 동작 안 함."""
    amin = g['angle_min']
    ang, inc = scan_geom(**g)
    # 차 앞 1.1 m 에서 진행 방향과 50° 기울어진 벽 (왼쪽으로 열림) + 오른쪽 벽
    d = np.array([np.cos(np.deg2rad(40)), np.sin(np.deg2rad(40))])   # 벽 방향 (수직에서 50°)
    p0 = np.array([1.1, 0.0])
    segs = [tuple(np.r_[p0 - 3 * d, p0 + 6 * d]), (-1, -0.6, 0.5, -0.6)]
    r, _, _ = make_scan(g, segs, tea_blind=False)
    cfg = GapFollowConfig(use_front_block=True, use_steer_rate_limit=False).validate()
    _, _, dbg = compute_drive(r, amin, inc, cfg)
    assert dbg['front'] < cfg.front_block_dist
    assert not dbg['front_block']

def test_select_gap_full_width_hysteresis_and_40deg_window():
    """전체 폭 기준 히스테리시스(+25%) 및 ±40도 각도 창 동작 확인."""
    starts = np.array([10, 60])
    ends = np.array([20, 70])
    sel_angles = np.linspace(-1.0, 1.0, 100)
    mid0 = 0.5 * (sel_angles[10] + sel_angles[19])
    # 35도(0.61 rad) 떨어진 prev_alpha도 ±40도(0.70 rad) 창 안에서 히스테리시스 적용
    prev_alpha = mid0 - 0.55
    got = select_gap(starts, ends, np.array([0.40, 0.48]), 0.31, sel_angles=sel_angles, prev_alpha=prev_alpha, hyst_bonus=0.25)
    assert got == (10, 20), f"expected sticky gap (10, 20) (0.40*1.25=0.50 > 0.48), got {got}"
    # 반대편이 충분히 넓으면(0.55 > 0.50) 전환
    got2 = select_gap(starts, ends, np.array([0.40, 0.55]), 0.31, sel_angles=sel_angles, prev_alpha=prev_alpha, hyst_bonus=0.25)
    assert got2 == (60, 70), f"expected wider gap (60, 70), got {got2}"


def test_corridor_mode_passes_narrow_gap_without_double_counting():
    """실제 틈 0.50m, 차 반폭 ±0.20m(총 0.40m)일 때 corridor 모드는 이중 차감 없이 중앙 틈을 통과한다."""
    n = 720
    ang = np.linspace(-np.pi, np.pi, n, endpoint=False)
    inc = float(ang[1] - ang[0])
    # 덕트 내부: 사방 1.5m 벽, 정면 x=1.5m 벽에 폭 0.50m(|y| < 0.25m) 문만 4.0m로 뚫림
    ranges = np.full(n, 1.5)
    for i, a in enumerate(ang):
        if -np.pi / 4 < a < np.pi / 4 and abs(1.5 * np.tan(a)) < 0.25:
            ranges[i] = 4.0
    cfg = GapFollowConfig(
        use_corridor=True, use_disparity=False, half_width=0.20,
        gap_threshold=2.0, min_gap_width=0.31, max_range=5.0,
    )
    steer, speed, dbg = compute_drive(ranges, float(ang[0]), inc, cfg)
    assert dbg['ok'] is True
    assert abs(dbg['alpha']) < np.deg2rad(5.0)
    assert speed > 0.0


def test_corridor_mode_blocks_too_narrow_gap():
    """실제 틈 0.34m, 차 반폭 ±0.20m(총 0.40m)이면 물리적으로 못 지나가므로 틈이 막힌다."""
    n = 720
    ang = np.linspace(-np.pi, np.pi, n, endpoint=False)
    inc = float(ang[1] - ang[0])
    ranges = np.full(n, 1.5)
    for i, a in enumerate(ang):
        if -np.pi / 4 < a < np.pi / 4 and abs(1.5 * np.tan(a)) < 0.17:
            ranges[i] = 4.0
    cfg = GapFollowConfig(
        use_corridor=True, use_disparity=False, half_width=0.20,
        gap_threshold=2.0, min_gap_width=0.31, max_range=5.0,
    )
    steer, speed, dbg = compute_drive(ranges, float(ang[0]), inc, cfg)
    assert dbg['ok'] is False


def test_relative_corner_gap_none_keeps_smooth_speed():
    """relative 모드 코너 진입 중 일시적 gap=None 시, 조향은 먼 코너를 향하고 속도는 min_speed로 급감속하지 않는다."""
    n = 720
    ang = np.linspace(-np.pi, np.pi, n, endpoint=False)
    inc = float(ang[1] - ang[0])
    ranges = np.full(n, 0.8)
    for i, a in enumerate(ang):
        if abs(a) <= np.deg2rad(15.0):
            ranges[i] = 2.2
        elif np.deg2rad(-36.5) <= a <= np.deg2rad(-35.0):
            ranges[i] = 5.0
    cfg = GapFollowConfig(
        use_disparity=False, median_window=1, min_gap_width=0.31,
        gap_threshold_mode='relative', gap_threshold_ratio=0.75, gap_threshold_min=0.8,
        max_range=5.0, max_speed=3.0, min_speed=1.0, front_slowdown_distance=1.7,
    )
    steer, speed, dbg = compute_drive(ranges, float(ang[0]), inc, cfg)
    assert dbg['fallback'] is True
    assert steer < 0.0                  # 오른쪽 먼 코너로 미리 조향
    assert speed > cfg.min_speed        # 1.0 m/s로 급감속(움찔)하지 않고 부드럽게 유지
