"""Follow the Gap 계산부 — ROS 의존성 없는 순수 함수 (pytest 대상).

흐름은 수업 코드(ailab reactive_node.py)와 같다:
  전처리 → 버블 → 최대 gap → 목표점 → 조향/속도

기능 스위치 (전부 False면 수업 방식 기준선):
  use_preprocess       : 0/inf/nan 무효 처리, 자차 영역(15cm) 제거, ±120°·5m ROI, 중간값 필터
  use_disparity        : 차폭+여유를 고려한 disparity extender
  use_speed_control    : 조향각·앞쪽 거리 연속 함수로 속도 결정
  use_steer_rate_limit : 조향 변화량 제한 (노드에서 이전 조향과 dt로 적용)
  use_pp_steer         : 목표점까지 각도 α·거리 ld 로 pure pursuit 조향 atan(2·wheelbase·sin α / ld)
                         (수업은 조향 = α 라서 커브에서 안쪽 벽 접선 방향(α≈40°)을 보고 최대 조향 → 안쪽 벽 충돌)

인덱스는 하드코딩하지 않는다. 모든 각도↔인덱스 변환은 angle_min, angle_increment로 한다.
(시뮬 270°/1080점, 실차 YDLiDAR TEA 300°/1515점 모두 그대로 동작)
"""

from dataclasses import dataclass, fields

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view


@dataclass
class GapFollowConfig:
    # ── 기능 스위치 ──
    use_preprocess: bool = False
    use_disparity: bool = False
    use_speed_control: bool = False
    use_steer_rate_limit: bool = False
    use_pp_steer: bool = False           # 목표점(각도, 거리) → pure pursuit 조향각 (끄면 수업: 조향 = 목표 각도)

    # ── 기준선(수업) 전처리 ──
    baseline_fov_deg: float = 180.0      # 앞쪽 시야 전체 폭
    baseline_max_range: float = 10.0     # [m]
    smoothing_window: int = 5            # 이동평균 빔 개수

    # ── use_preprocess ──
    roi_half_angle_deg: float = 120.0    # 앞쪽 ±각도
    roi_max_range: float = 5.0           # [m] 이보다 먼 값은 이 값으로 자름
    min_valid_range: float = 0.15        # [m] 이보다 가까운 점은 자차/가짜 점 → 무효
    median_window: int = 5               # 홀수 권장

    # ── 버블 / gap ──
    bubble_radius: float = 0.45          # [m]
    gap_min_range: float = 0.0           # [m] 이 값보다 먼 빔만 gap(주행 가능)

    # ── use_disparity ──
    car_width: float = 0.31              # [m]
    disparity_margin: float = 0.10       # [m] 한쪽 여유
    disparity_threshold: float = 0.30    # [m] 이웃 빔 거리 차가 이보다 크면 disparity

    # ── 조향 ──
    max_steering_angle_deg: float = 24.0
    wheelbase: float = 0.33              # [m] use_pp_steer. 시뮬 기본값 (TODO: E0에서 실차 실측)
    pp_lookahead_min: float = 0.5        # [m] use_pp_steer: 목표점 거리를 이 범위로 제한
    pp_lookahead_max: float = 2.0
    max_steer_rate_deg: float = 360.0    # [deg/s] use_steer_rate_limit

    # ── 속도 ──
    max_speed: float = 1.0               # [m/s] 항상 적용하는 최종 상한 (실차 첫 주행 1.0 이하)
    straight_speed: float = 1.5          # 기준선 계단식 속도
    corner_speed: float = 1.0
    sharp_corner_speed: float = 0.5
    sharp_steer_deg: float = 20.0        # 기준선 계단식: |조향| > 이 값이면 급코너 속도
    corner_steer_deg: float = 10.0       # 기준선 계단식: |조향| > 이 값이면 코너 속도
    front_half_angle_deg: float = 5.0    # 앞쪽 대표 거리 = 이 범위 중간값
    front_slowdown_distance: float = 2.5
    front_stop_distance: float = 0.7
    min_speed: float = 0.5               # use_speed_control 하한
    speed_steer_gain: float = 1.0        # |조향|/최대조향 1일 때 (max-min)*gain 만큼 감속

    @classmethod
    def from_dict(cls, d):
        names = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in d.items() if k in names})


# ───────────────────────── 각도/인덱스 ─────────────────────────

def angle_window_indices(n, angle_min, angle_increment, lo, hi):
    """각도 구간 [lo, hi] 에 들어가는 빔의 slice (start, end) — end 미포함. 스캔 범위로 잘림."""
    lo = max(lo, angle_min)
    hi = min(hi, angle_min + (n - 1) * angle_increment)
    start = int(np.ceil((lo - angle_min) / angle_increment - 1e-9))
    end = int(np.floor((hi - angle_min) / angle_increment + 1e-9)) + 1
    start = int(np.clip(start, 0, n))
    end = int(np.clip(end, start, n))
    return start, end


def index_to_angle(i, angle_min, angle_increment):
    return angle_min + i * angle_increment


# ───────────────────────── 전처리 ─────────────────────────

def preprocess_baseline(ranges, max_range, window):
    """수업 방식: nan/-inf/음수 → 0(주행 불가), +inf → max, clip, 이동평균(same)."""
    r = np.asarray(ranges, dtype=float).copy()
    r = np.nan_to_num(r, nan=0.0, posinf=max_range, neginf=0.0)
    r = np.clip(r, 0.0, max_range)
    if window > 1 and r.size >= window:
        r = np.convolve(r, np.ones(window) / window, mode='same')
    return r


def invalid_mask(ranges, min_valid, range_min=0.0, range_max=np.inf):
    """무효 빔: nan, ±inf, 0 이하, min_valid(자차 영역) 미만, 센서 범위 밖."""
    r = np.asarray(ranges, dtype=float)
    lo = max(min_valid, range_min)
    with np.errstate(invalid='ignore'):
        bad = ~np.isfinite(r) | (r <= 0.0) | (r < lo)
        if np.isfinite(range_max) and range_max > 0.0:
            bad |= r > range_max
    return bad


def fill_invalid(ranges, bad):
    """무효 빔을 좌·우 가장 가까운 유효 빔 중 더 가까운 거리로 채운다 (보수적).

    무효 빔을 '바로 앞 장애물(0)'로도, '뚫린 공간(max)'으로도 보지 않고
    주변 유효 측정값을 따르게 한다. 유효 빔이 하나도 없으면 None.
    """
    r = np.asarray(ranges, dtype=float)
    n = r.size
    if n == 0 or bad.all():
        return None
    idx = np.arange(n)
    left = np.maximum.accumulate(np.where(~bad, idx, -1))
    right = np.minimum.accumulate(np.where(~bad, idx, n)[::-1])[::-1]
    safe = np.where(bad, 0.0, r)
    left_val = np.where(left >= 0, safe[np.clip(left, 0, n - 1)], np.inf)
    right_val = np.where(right < n, safe[np.clip(right, 0, n - 1)], np.inf)
    return np.where(bad, np.minimum(left_val, right_val), r)


def median_filter(x, window):
    """가장자리 edge 패딩 후 sliding window 중간값 (벡터화)."""
    x = np.asarray(x, dtype=float)
    if window <= 1 or x.size == 0:
        return x.copy()
    k = int(window)
    pad_l = k // 2
    pad_r = k - 1 - pad_l
    padded = np.pad(x, (pad_l, pad_r), mode='edge')
    return np.median(sliding_window_view(padded, k), axis=1)


def preprocess_robust(ranges, cfg, range_min=0.0, range_max=np.inf):
    """use_preprocess 전처리. (처리된 배열, 유효 빔 비율) — 유효 빔이 없으면 (None, 0)."""
    r = np.asarray(ranges, dtype=float)
    bad = invalid_mask(r, cfg.min_valid_range, range_min, range_max)
    valid_ratio = float(1.0 - bad.mean()) if r.size else 0.0
    filled = fill_invalid(r, bad)
    if filled is None:
        return None, 0.0
    out = median_filter(filled, cfg.median_window)
    return np.minimum(out, cfg.roi_max_range), valid_ratio


# ───────────────────────── 버블 / disparity ─────────────────────────

def closest_point(proc):
    """0(주행 불가 표시)은 무시하고 가장 가까운 빔 (index, 거리). 없으면 (-1, inf)."""
    valid = np.where(proc > 0.0, proc, np.inf)
    if valid.size == 0:
        return -1, np.inf
    i = int(np.argmin(valid))
    return i, float(valid[i])


def apply_bubble(proc, closest_i, closest_d, radius, angle_increment):
    """가장 가까운 장애물 주변 빔을 0으로 지운다 (수업 방식)."""
    out = proc.copy()
    if closest_i < 0 or not np.isfinite(closest_d):
        return out
    ang = np.arctan2(radius, max(closest_d, 1e-3))
    k = int(np.ceil(ang / angle_increment))
    out[max(0, closest_i - k):min(out.size, closest_i + k + 1)] = 0.0
    return out


def disparity_extend(proc, angle_increment, half_width, threshold):
    """Disparity extender: 이웃 빔 거리 차가 threshold보다 크면 가까운 쪽 거리를
    먼 쪽 방향으로 (half_width 를 덮는 각도만큼) 덮어쓴다. 벽에 붙은 상자 모서리 대비."""
    r = np.asarray(proc, dtype=float)
    n = r.size
    if n < 2:
        return r.copy()
    diff = np.diff(r)
    k_idx = np.flatnonzero(np.abs(diff) > threshold)
    if k_idx.size == 0:
        return r.copy()
    near = np.minimum(r[k_idx], r[k_idx + 1])
    beams = np.ceil(np.arctan2(half_width, np.maximum(near, 1e-3)) / angle_increment).astype(int)
    rising = diff[k_idx] > 0      # 오른쪽(i+1)이 더 멀다 → i+1 부터 위로 덮음
    start = np.where(rising, k_idx + 1, k_idx - beams + 1)
    end = np.where(rising, k_idx + 1 + beams, k_idx + 1)
    idx = np.arange(n)
    cover = (idx[None, :] >= start[:, None]) & (idx[None, :] < end[:, None])
    ext = np.where(cover, near[:, None], np.inf).min(axis=0)
    return np.minimum(r, ext)


# ───────────────────────── gap / 목표점 ─────────────────────────

def find_max_gap(free, min_range=0.0):
    """free > min_range 인 연속 구간 중 가장 긴 것 (start, end) — end 미포함. 없으면 (0, 0)."""
    mask = np.asarray(free) > min_range
    if not mask.any():
        return 0, 0
    padded = np.concatenate(([False], mask, [False])).astype(np.int8)
    t = np.diff(padded)
    starts = np.flatnonzero(t == 1)
    ends = np.flatnonzero(t == -1)
    j = int(np.argmax(ends - starts))
    return int(starts[j]), int(ends[j])


def find_best_point(start, end, ranges, center_ties=False, tie_tol=1e-6):
    """gap 안에서 가장 먼 빔 (수업 기본 방식).

    center_ties: 최댓값과 같은 빔이 여러 개면(ROI 거리 clip 으로 흔함) 그중 가장 긴
    연속 구간의 가운데를 고른다. argmax 는 첫 번째(오른쪽 끝)를 골라 한쪽으로 쏠린다.
    """
    if end <= start:
        return start
    g = np.asarray(ranges[start:end], dtype=float)
    if not center_ties:
        return start + int(np.argmax(g))
    s, e = find_max_gap(g >= g.max() - tie_tol, 0.5)
    return start + (s + e - 1) // 2


# ───────────────────────── 속도 / 조향 ─────────────────────────

def speed_baseline(front, steer, cfg):
    """수업 determine_speed 계단식."""
    a = abs(steer)
    if front < cfg.front_stop_distance:
        return cfg.sharp_corner_speed
    if front < cfg.front_slowdown_distance or a > np.deg2rad(cfg.sharp_steer_deg):
        return cfg.sharp_corner_speed
    if a > np.deg2rad(cfg.corner_steer_deg):
        return cfg.corner_speed
    return cfg.straight_speed


def speed_control(front, steer, cfg):
    """조향이 클수록, 앞이 가까울수록 선형 감속. [min_speed, max_speed]."""
    vmax, vmin = cfg.max_speed, min(cfg.min_speed, cfg.max_speed)
    max_steer = np.deg2rad(cfg.max_steering_angle_deg)
    s = min(abs(steer) / max_steer, 1.0) if max_steer > 0 else 0.0
    v_steer = vmax - (vmax - vmin) * cfg.speed_steer_gain * s
    span = cfg.front_slowdown_distance - cfg.front_stop_distance
    f = 1.0 if span <= 0 else float(np.clip((front - cfg.front_stop_distance) / span, 0.0, 1.0))
    v_front = vmin + (vmax - vmin) * f
    return float(np.clip(min(v_steer, v_front), vmin, vmax))


def pure_pursuit_steer(alpha, dist, wheelbase, ld_min, ld_max):
    """목표점 (차 기준 각도 alpha[rad], 거리 dist[m]) → 조향각. ld 는 [ld_min, ld_max] 로 제한."""
    ld = float(np.clip(dist, ld_min, ld_max))
    return float(np.arctan2(2.0 * wheelbase * np.sin(alpha), ld))


def limit_steer_rate(prev, target, max_rate_rad_s, dt):
    """한 주기 조향 변화량을 max_rate*dt 로 제한."""
    step = max(max_rate_rad_s * max(dt, 0.0), 0.0)
    return float(prev + np.clip(target - prev, -step, step))


# ───────────────────────── 전체 한 주기 ─────────────────────────

def compute_drive(ranges, angle_min, angle_increment, cfg,
                  range_min=0.0, range_max=np.inf):
    """LaserScan 한 장 → (조향각[rad], 속도[m/s], debug dict). 조향 변화량 제한은 노드에서.

    gap을 못 찾거나 유효 데이터가 없으면 속도 0 (정지).
    """
    ranges = np.asarray(ranges, dtype=float)
    n = ranges.size
    dbg = {'valid_ratio': 1.0, 'ok': False}
    if n == 0 or angle_increment <= 0.0:
        return 0.0, 0.0, dbg

    # [1] 앞쪽 ROI + 전처리
    if cfg.use_preprocess:
        half = np.deg2rad(cfg.roi_half_angle_deg)
    else:
        half = np.deg2rad(cfg.baseline_fov_deg) / 2.0
    s0, s1 = angle_window_indices(n, angle_min, angle_increment, -half, half)
    if s1 <= s0:
        return 0.0, 0.0, dbg
    if cfg.use_preprocess:
        proc, dbg['valid_ratio'] = preprocess_robust(ranges[s0:s1], cfg, range_min, range_max)
        if proc is None:
            return 0.0, 0.0, dbg
    else:
        proc = preprocess_baseline(ranges[s0:s1], cfg.baseline_max_range, cfg.smoothing_window)

    # [1.5] disparity extender
    work = proc
    if cfg.use_disparity:
        half_w = cfg.car_width / 2.0 + cfg.disparity_margin
        work = disparity_extend(proc, angle_increment, half_w, cfg.disparity_threshold)

    # [2] 버블
    ci, cd = closest_point(work)
    free = apply_bubble(work, ci, cd, cfg.bubble_radius, angle_increment)

    # [3] 최대 gap, [4] 목표점
    g0, g1 = find_max_gap(free, cfg.gap_min_range)
    if g1 <= g0:
        return 0.0, 0.0, dbg
    best = find_best_point(g0, g1, free, center_ties=cfg.use_preprocess)

    # [5] 조향
    max_steer = np.deg2rad(cfg.max_steering_angle_deg)
    alpha = index_to_angle(s0 + best, angle_min, angle_increment)
    if cfg.use_pp_steer:
        steer = pure_pursuit_steer(alpha, float(work[best]), cfg.wheelbase,
                                   cfg.pp_lookahead_min, cfg.pp_lookahead_max)
    else:
        steer = alpha
    steer = float(np.clip(steer, -max_steer, max_steer))

    # [6] 앞쪽 대표 거리 = ±front_half_angle 중간값
    #     기준선: 수업처럼 정면 구간만 따로 잘라 이동평균 전처리 후 양수의 중간값
    #     use_preprocess: ROI 전처리 결과(무효값 채움·중간값 필터 적용)에서 같은 구간
    fh = np.deg2rad(cfg.front_half_angle_deg)
    f0, f1 = angle_window_indices(n, angle_min, angle_increment, -fh, fh)
    if cfg.use_preprocess:
        front_vals = proc[max(f0 - s0, 0):max(f1 - s0, 0)]
    else:
        front_vals = preprocess_baseline(ranges[f0:f1], cfg.baseline_max_range,
                                         cfg.smoothing_window)
    front_vals = front_vals[front_vals > 0.0]
    front = float(np.median(front_vals)) if front_vals.size else 0.0

    # [7] 속도
    if cfg.use_speed_control:
        speed = speed_control(front, steer, cfg)
    else:
        speed = speed_baseline(front, steer, cfg)
    speed = float(min(speed, cfg.max_speed))

    dbg.update(ok=True, front=front, closest=cd, gap=(s0 + g0, s0 + g1),
               best_index=s0 + best, alpha=alpha)
    return steer, speed, dbg
