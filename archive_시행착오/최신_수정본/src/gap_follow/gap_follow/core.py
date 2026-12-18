"""Follow the Gap 계산부 — ROS 의존성 없는 순수 함수 (pytest 대상).

algorithm
  baseline : 수업 흐름을 재구현한 기준선(수업 학생용 템플릿 기반), ailab reactive_node.py 빈칸을 채움. 이동평균 → 가장 가까운 점 버블 → 최대 gap(점 개수)
             → 가장 먼 점, 조향 = 목표 각도, 계단식 속도. 아래 토글은 전부 무시(꺼진 상태로 고정).
  improved : 1~7단계 (scan 한 장마다, 단계마다 별도 함수)
    1 값 정리       sanitize            0·min_valid 미만 → NaN(모름), inf·max_range 이상 → max_range(빈 공간)
    2 짧은 구멍 보간 interp_short_gaps   연속 NaN ≤ max_fill_gap 만 선형 보간, 긴 구멍은 NaN 유지
    3 중간값 필터    nan_median_filter   NaN 무시
    4 ROI          roi_slices          safety ±safety_fov_deg (5·7단계), select ±select_fov_deg (6단계)
    5 끊김점+확장    find_breakpoints + extend_corners   (use_disparity, disparity_mode fixed|adaptive)
                    hole_mode: none | bridge (NaN 구멍 양끝을 비교해 모서리 검출) |
                               bridge_fill (bridge + 구멍을 먼 쪽 값으로 채움)  — find_hole_edges
    6 틈 선택       gap_threshold_value + front_block + find_gaps + select_gap + choose_target
                    틈 기준 fixed|relative·실제 폭(m)·target_mode
                    use_front_block (기본 off): 정면이 가까울 때만 정면 벽 점을 틈에서 뺌
    7 속도          speed_improved      (use_speed_control) 조향각·정면 거리·측면 거리
      조향 변화량 제한(use_steer_rate_limit)은 이전 조향과 dt 가 필요해서 노드/평가 스크립트에서.

토글 (기존 이름 유지, algorithm=improved 에서만 의미 있음)
  use_preprocess       : 1~4단계. 끄면 수업식 값 정리(nan→0, inf→max_range)만, 보간·필터 없음, ROI 하나(select)
  use_disparity        : 5단계
  use_pp_steer         : 6단계 목표점 → pure pursuit 조향. 끄면 조향 = 목표 각도
  use_steer_rate_limit : 7단계 조향 평활화
  use_speed_control    : 7단계 속도. 끄면 수업 계단식

인덱스는 하드코딩하지 않는다. 모든 각도↔인덱스 변환은 angle_min, angle_increment, len(ranges) 로 한다.
(시뮬 270°/1080점, 실차 YDLiDAR TEA 360°/1515점 모두 그대로 동작)

참고(아이디어만, 코드 복사 없음):
  - 적응형 끊김점 d_max = r·sinΔφ/sin(λ−Δφ) + 3σ, λ=10°, σ=0.03:
    ForzaETH race_stack perception/detect.py, HMCL-UNIST UNICORN perception/src/detect.cpp (MIT)
  - 틈 중앙 목표·각도 단위 설정: UNICORN controller/ftg/ftg.py (MIT)
pp-steer-v1 태그 시점의 구현(토글이 수업 흐름 위에 붙던 방식)은 git 태그로 재현.
"""

import warnings
from dataclasses import dataclass, fields

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

ALGORITHMS = ('baseline', 'improved')
DISPARITY_MODES = ('fixed', 'adaptive')
BP_REFS = ('near', 'current')
TARGET_MODES = ('furthest', 'center', 'balanced')
GAP_THRESHOLD_MODES = ('fixed', 'relative')
HOLE_MODES = ('none', 'bridge', 'bridge_fill')


@dataclass
class GapFollowConfig:
    algorithm: str = 'improved'          # baseline | improved

    # ── 토글 (improved 전용) ──
    use_preprocess: bool = True          # 1~4단계
    use_disparity: bool = True           # 5단계
    use_pp_steer: bool = True            # 6단계 목표점 → pure pursuit 조향
    use_steer_rate_limit: bool = True    # 7단계 조향 평활화
    use_speed_control: bool = True       # 7단계 속도 조절

    # ── baseline (수업) ──
    baseline_fov_deg: float = 180.0      # 앞쪽 시야 전체 폭
    baseline_max_range: float = 10.0     # [m]
    smoothing_window: int = 5            # 이동평균 빔 개수
    bubble_radius: float = 0.45          # [m] 가장 가까운 점 버블
    gap_min_range: float = 0.0           # [m] 이 값보다 먼 빔만 gap

    # ── 1~4 전처리 ──
    min_valid_range: float = 0.15        # [m] 이보다 가까우면 NaN (YDLiDAR range_min, 자차 가짜 점)
    max_range: float = 5.0               # [m] 이 이상·inf → max_range (빈 공간)
    max_fill_gap: int = 5                # 연속 NaN 이 이 개수 이하일 때만 선형 보간
    median_window: int = 5               # NaN 무시 중간값 필터 창 (baseline 은 안 씀)
    select_fov_deg: float = 90.0         # 6단계 틈 선택 범위 ±[deg]
    safety_fov_deg: float = 120.0        # 5단계 모서리 확장·7단계 측면 거리 범위 ±[deg] (센서 시야로 잘림)
    scan_half_fov_deg: float = 135.0     # ±[deg] 이 밖의 점은 어떤 단계에서도 안 씀 (TEA ±180° 의 차 뒤 부품 차단, 시뮬 ±135° 와 같게)

    # ── 5 끊김점 + disparity extender ──
    disparity_mode: str = 'adaptive'     # fixed | adaptive
    disparity_threshold: float = 0.30    # [m] fixed: 이웃 거리 차 > 이 값이면 모서리
    lambda_deg: float = 10.0             # adaptive: 벽 입사각 기준 λ
    sigma: float = 0.03                  # [m] adaptive: 거리 노이즈 σ
    bp_ref: str = 'near'                 # adaptive 기준 거리: near=min(r_i, r_i+1) | current=r_i+1 (ForzaETH/UNICORN: 현재 점)
    half_width: float = 0.20             # [m] 모서리 확장 0.20m (차 반폭 0.155m + 여유 약 4.5cm), 먼 쪽으로 덮음. 시뮬 b0.4 최소 여유 최대(4 cm)
    car_width: float = 0.31              # [m] 실측 (11/19). 측면 거리 계산에 사용
    # 실차 TEA: 모서리 옆이 연속으로 0(→NaN)이라 이웃 비교로는 모서리를 못 잡음 (docs 11/25 관찰)
    hole_mode: str = 'none'              # none | bridge: 구멍 양끝 비교로 모서리 검출 | bridge_fill: + 구멍을 먼 쪽 값으로 채움
    max_bridge: int = 20                 # [점] 이 길이 이하 NaN 구멍만 건너 비교 (길면 사이에 물체가 숨을 수 있어 모름 유지)

    # ── 6 틈 선택 ──
    gap_threshold_mode: str = 'fixed'    # fixed: gap_threshold | relative: select 범위 최대 거리 × ratio (≥ min)
    gap_threshold: float = 1.0           # [m] fixed: 이 거리 이상인 점이 이어진 구간 = 틈. NaN·미만에서 끊김
    gap_threshold_ratio: float = 0.5     # relative: 틈 기준 = select 범위 최대 거리 × 이 값
    gap_threshold_min: float = 1.0       # [m] relative 하한 (옆 벽 0.5 m 는 늘 제외되게)
    min_gap_width: float = 0.31          # [m] 실제 폭 = 각도 폭 × 틈 안 최소 거리. 미만이면 후보 제외
    target_mode: str = 'center'          # furthest | center | balanced
    balance_lookahead: float = 1.5       # [m] balanced: 목표 방향 앞 이 거리 안의 점으로 좌우 여유 비교
    use_gap_stability: bool = False     # Stateful node/replay only; preserve stateless callers.
    gap_switch_width_ratio: float = 1.35
    gap_switch_hold_s: float = 0.20
    gap_target_tau_s: float = 0.25
    gap_reverse_small_deg: float = 15.0
    gap_reverse_confirm_s: float = 0.30
    gap_straight_release_s: float = 0.30
    # 정면이 막혔을 때만 정면 벽 점을 틈에서 뺌 (12/3 실차 코너: 1 m 너머 정면 벽이 틈에 들어가 늦게 꺾음)
    use_front_block: bool = False        # 끄면 기존과 같음
    front_block_dist: float = 1.5        # [m] 정면 거리(±front_half_angle_deg 중간값) < 이 값일 때만 동작
    front_block_half_deg: float = 30.0   # ±[deg] 이 범위 안의 점만 뺌
    front_block_margin: float = 0.5      # [m] 거리 < 정면 거리 + 이 값인 점만 뺌 (정면 벽, 비스듬한 부분 포함)
    front_block_fit_deg: float = 15.0    # ±[deg] 정면 벽 기울기를 볼 점 범위 (직선 맞춤)
    front_block_max_incidence_deg: float = 25.0  # 정면 벽이 진행 방향 수직에서 이 각도 이하로 기울었을 때만 = 막다른 벽.
                                         # 12/3 실차 코너 −3~7°, 시뮬 반원 커브 바깥 벽 48~75° (커브에선 안 켜지게)

    # ── 조향 ──
    max_steering_angle_deg: float = 24.0  # 실측 약 24° (11/19)
    wheelbase: float = 0.33              # [m] use_pp_steer. 실측 (11/19)
    lidar_offset_x: float = 0.29         # [m] LiDAR 가 뒷축에서 앞으로. 실측 (11/19, 높이 0.13 m)
    pp_lookahead_min: float = 0.5        # [m] use_pp_steer: 목표점 거리를 이 범위로 제한
    pp_lookahead_max: float = 1.5
    max_steer_rate_deg: float = 360.0    # [deg/s] use_steer_rate_limit

    # ── 속도 ──
    max_speed: float = 1.0               # [m/s] 항상 적용하는 최종 상한 (실차 첫 주행 1.0 이하)
    straight_speed: float = 1.5          # 수업 계단식 속도
    corner_speed: float = 1.0
    sharp_corner_speed: float = 0.5
    sharp_steer_deg: float = 20.0        # 수업 계단식: |조향| > 이 값이면 급코너 속도
    corner_steer_deg: float = 10.0       # 수업 계단식: |조향| > 이 값이면 코너 속도
    front_half_angle_deg: float = 5.0    # 정면 거리 = 이 범위 중간값
    front_slowdown_distance: float = 2.5
    front_stop_distance: float = 0.7     # 정면 거리가 이보다 가까우면 min_speed (감속 끝점)
    stop_dist: float = 0.35              # [m] 틈 후보 없을 때: 정면 거리 < 이 값이면 정지, 아니면 min_speed
    stop_without_gap: bool = False      # 틈 후보가 없으면 속도를 0으로 제한
    use_reverse_recovery: bool = False  # 막힘 지속 시 왔던 경로로 저속 후진 후 다른 방향 틈 우선 선택
    reverse_trigger_s: float = 0.50     # [s] 연속 막힘 지속 시간 후 후진 진입
    reverse_speed: float = 0.40         # [m/s] 보수적 후진 속도
    reverse_distance: float = 0.50      # [m] 목표 후진 거리
    reverse_max_s: float = 2.00         # [s] 1회 후진 최대 시간
    reverse_avoid_s: float = 1.50       # [s] 후진 직후 막혔던 방향을 피하는 유지 시간
    reverse_max_attempts: int = 2       # 연속 최대 후진 시도 횟수 (초과 시 완전 정지)
    min_speed: float = 0.5               # use_speed_control 하한, 틈 없을 때 저속
    speed_steer_gain: float = 1.0        # |조향|/최대조향 1일 때 (max-min)*gain 만큼 감속
    side_slow_dist: float = 0.25         # [m] 차 옆면 기준 거리(LiDAR 거리 − 차폭/2)가 이보다 가까우면 감속
    side_min_angle_deg: float = 45.0     # 측면 거리를 볼 각도: |θ| ≥ 이 값 (safety 범위까지)

    @classmethod
    def from_dict(cls, d):
        names = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in d.items() if k in names})

    def validate(self):
        """문자열 선택값 확인. 잘못되면 ValueError."""
        for name, allowed in (('algorithm', ALGORITHMS), ('disparity_mode', DISPARITY_MODES),
                              ('bp_ref', BP_REFS), ('target_mode', TARGET_MODES),
                              ('gap_threshold_mode', GAP_THRESHOLD_MODES),
                              ('hole_mode', HOLE_MODES)):
            if getattr(self, name) not in allowed:
                raise ValueError(f'{name}={getattr(self, name)!r} (가능: {"|".join(allowed)})')
        if self.max_fill_gap < 0 or self.median_window < 1 or self.max_bridge < 1:
            raise ValueError('max_fill_gap >= 0, median_window >= 1, max_bridge >= 1')
        if (not np.isfinite(self.gap_switch_width_ratio) or self.gap_switch_width_ratio < 1.
                or not np.isfinite(self.gap_switch_hold_s) or not 0. <= self.gap_switch_hold_s <= 1.
                or not np.isfinite(self.gap_target_tau_s) or not 0. < self.gap_target_tau_s <= 1.):
            raise ValueError('Invalid gap stability parameters')
        if (not np.isfinite(self.gap_reverse_small_deg) or not 0. < self.gap_reverse_small_deg <= 45.
                or not np.isfinite(self.gap_reverse_confirm_s) or not 0. <= self.gap_reverse_confirm_s <= .5):
            raise ValueError('Invalid gap reversal parameters')
        if (not isinstance(self.use_gap_stability, bool)
                or not np.isfinite(self.gap_straight_release_s)
                or not 0. <= self.gap_straight_release_s <= 2.):
            raise ValueError('Invalid gap straight-release parameters')
        if (not isinstance(self.use_reverse_recovery, bool)
                or not np.isfinite(self.reverse_trigger_s) or not 0.1 <= self.reverse_trigger_s <= 3.0
                or not np.isfinite(self.reverse_speed) or not 0.1 <= self.reverse_speed <= 1.0
                or not np.isfinite(self.reverse_distance) or not 0.1 <= self.reverse_distance <= 1.5
                or not np.isfinite(self.reverse_max_s) or not 0.2 <= self.reverse_max_s <= 5.0
                or not np.isfinite(self.reverse_avoid_s) or not 0.0 <= self.reverse_avoid_s <= 5.0
                or isinstance(self.reverse_max_attempts, bool)
                or not isinstance(self.reverse_max_attempts, int)
                or not 1 <= self.reverse_max_attempts <= 5):
            raise ValueError('Invalid reverse recovery parameters')
        return self

    @property
    def steer_rate_limit_active(self):
        """노드/평가에서 조향 변화량 제한을 적용할지 (baseline 은 항상 끔)."""
        return self.algorithm == 'improved' and self.use_steer_rate_limit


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


# ───────────────────────── 공통: 조향/속도 ─────────────────────────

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


def speed_control(front, steer, cfg, side_clear=np.inf):
    """조향이 클수록, 정면이 가까울수록, 차 옆면 거리가 side_slow_dist 보다 가까울수록 선형 감속.
    결과는 [min_speed, max_speed]."""
    vmax, vmin = cfg.max_speed, min(cfg.min_speed, cfg.max_speed)
    max_steer = np.deg2rad(cfg.max_steering_angle_deg)
    s = min(abs(steer) / max_steer, 1.0) if max_steer > 0 else 0.0
    v_steer = vmax - (vmax - vmin) * cfg.speed_steer_gain * s
    span = cfg.front_slowdown_distance - cfg.front_stop_distance
    f = 1.0 if span <= 0 else float(np.clip((front - cfg.front_stop_distance) / span, 0.0, 1.0))
    v_front = vmin + (vmax - vmin) * f
    if cfg.side_slow_dist > 0 and np.isfinite(side_clear):
        g = float(np.clip(side_clear / cfg.side_slow_dist, 0.0, 1.0))
    else:
        g = 1.0
    v_side = vmin + (vmax - vmin) * g
    return float(np.clip(min(v_steer, v_front, v_side), vmin, vmax))


def pure_pursuit_steer(alpha, dist, wheelbase, ld_min, ld_max, lidar_x=0.0):
    """목표점 (LiDAR 기준 각도 alpha[rad], 거리 dist[m]) → 조향각.
    pure pursuit 는 뒷축 기준이므로 LiDAR 가 뒷축에서 앞으로 lidar_x[m] 인 만큼 옮겨서 계산.
    ld(뒷축→목표) 는 [ld_min, ld_max] 로 제한."""
    x = dist * np.cos(alpha) + lidar_x
    y = dist * np.sin(alpha)
    a = np.arctan2(y, x)
    ld = float(np.clip(np.hypot(x, y), ld_min, ld_max))
    return float(np.arctan2(2.0 * wheelbase * np.sin(a), ld))


def limit_steer_rate(prev, target, max_rate_rad_s, dt):
    """한 주기 조향 변화량을 max_rate*dt 로 제한."""
    step = max(max_rate_rad_s * max(dt, 0.0), 0.0)
    return float(prev + np.clip(target - prev, -step, step))


def _runs(mask):
    """True 가 이어진 구간들의 (starts, ends) — end 미포함."""
    padded = np.concatenate(([False], np.asarray(mask, bool), [False])).astype(np.int8)
    t = np.diff(padded)
    return np.flatnonzero(t == 1), np.flatnonzero(t == -1)


# ───────────────────────── baseline (수업 흐름 재구현 기준선) ─────────────────────────

def preprocess_baseline(ranges, max_range, window):
    """수업 방식: nan/-inf/음수 → 0(주행 불가), +inf → max, clip, 이동평균(same)."""
    r = np.asarray(ranges, dtype=float).copy()
    r = np.nan_to_num(r, nan=0.0, posinf=max_range, neginf=0.0)
    r = np.clip(r, 0.0, max_range)
    if window > 1 and r.size >= window:
        r = np.convolve(r, np.ones(window) / window, mode='same')
    return r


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


def find_max_gap(free, min_range=0.0):
    """free > min_range 인 연속 구간 중 가장 긴 것(점 개수) (start, end) — end 미포함. 없으면 (0, 0)."""
    starts, ends = _runs(np.asarray(free) > min_range)
    if starts.size == 0:
        return 0, 0
    j = int(np.argmax(ends - starts))
    return int(starts[j]), int(ends[j])


def find_best_point(start, end, ranges, center_ties=False, tie_tol=1e-6):
    """gap 안에서 가장 먼 빔.

    center_ties: 최댓값과 같은 빔이 여러 개면(max_range clip 으로 흔함) 그중 가장 긴
    연속 구간의 가운데를 고른다. argmax 는 첫 번째(오른쪽 끝)를 골라 한쪽으로 쏠린다.
    """
    if end <= start:
        return start
    g = np.nan_to_num(np.asarray(ranges[start:end], dtype=float), nan=-np.inf)
    if not center_ties:
        return start + int(np.argmax(g))
    s, e = find_max_gap(g >= g.max() - tie_tol, 0.5)
    return start + (s + e - 1) // 2


def compute_drive_baseline(ranges, angle_min, angle_increment, cfg):
    """수업 흐름 재구현 기준선 한 주기 (학생용 템플릿 기반). 토글·pp_steer 는 보지 않는다."""
    ranges = np.asarray(ranges, dtype=float)
    n = ranges.size
    dbg = {'valid_ratio': 1.0, 'ok': False}
    half = np.deg2rad(min(cfg.baseline_fov_deg / 2.0, cfg.scan_half_fov_deg))
    s0, s1 = angle_window_indices(n, angle_min, angle_increment, -half, half)
    if s1 <= s0:
        return 0.0, 0.0, dbg
    proc = preprocess_baseline(ranges[s0:s1], cfg.baseline_max_range, cfg.smoothing_window)
    ci, cd = closest_point(proc)
    free = apply_bubble(proc, ci, cd, cfg.bubble_radius, angle_increment)
    g0, g1 = find_max_gap(free, cfg.gap_min_range)
    if g1 <= g0:
        return 0.0, 0.0, dbg
    best = find_best_point(g0, g1, free)
    max_steer = np.deg2rad(cfg.max_steering_angle_deg)
    alpha = index_to_angle(s0 + best, angle_min, angle_increment)
    steer = float(np.clip(alpha, -max_steer, max_steer))

    # 정면 거리: 수업처럼 ±front_half_angle 구간만 따로 잘라 같은 전처리 후 양수의 중간값
    fh = np.deg2rad(cfg.front_half_angle_deg)
    f0, f1 = angle_window_indices(n, angle_min, angle_increment, -fh, fh)
    fv = preprocess_baseline(ranges[f0:f1], cfg.baseline_max_range, cfg.smoothing_window)
    fv = fv[fv > 0.0]
    front = float(np.median(fv)) if fv.size else 0.0
    speed = float(min(speed_baseline(front, steer, cfg), cfg.max_speed))
    dbg.update(ok=True, front=front, closest=cd, gap=(s0 + g0, s0 + g1),
               target_index=s0 + best, alpha=alpha, target_dist=float(proc[best]))
    return steer, speed, dbg


# ───────────────────────── improved 1~4: 전처리 ─────────────────────────

def sanitize(ranges, min_valid, max_range, range_max=np.inf):
    """1단계. 0·음수·nan·-inf·min_valid 미만 → NaN(모름), +inf·max_range 이상·센서 range_max 초과 → max_range."""
    r = np.asarray(ranges, dtype=float)
    with np.errstate(invalid='ignore'):
        unknown = np.isnan(r) | (r <= 0.0) | (r < min_valid)
        far = (r >= max_range) | np.isposinf(r)
        if np.isfinite(range_max) and range_max > 0.0:
            far |= r > range_max
    out = np.where(far, max_range, r)
    out[unknown] = np.nan
    return out


def interp_short_gaps(r, max_gap):
    """2단계. 양쪽이 유효값인 NaN 구간 중 길이 ≤ max_gap 만 선형 보간. 긴 구멍·가장자리 구멍은 NaN 유지."""
    r = np.asarray(r, dtype=float)
    nan = np.isnan(r)
    if max_gap <= 0 or not nan.any() or nan.all():
        return r.copy()
    idx = np.arange(r.size)
    starts, ends = _runs(nan)
    lengths = ends - starts
    ok = (lengths <= max_gap) & (starts > 0) & (ends < r.size)
    if not ok.any():
        return r.copy()
    run_id = np.cumsum(np.isin(idx, starts)) - 1          # NaN 위치의 구간 번호
    fill = nan & ok[np.clip(run_id, 0, None)]
    out = r.copy()
    out[fill] = np.interp(idx[fill], idx[~nan], r[~nan])
    return out


def nan_median_filter(x, window):
    """3단계. NaN 을 무시한 sliding window 중간값 (벡터화). 원래 NaN 인 점은 NaN 유지."""
    x = np.asarray(x, dtype=float)
    k = int(window)
    if k <= 1 or x.size == 0:
        return x.copy()
    pad_l = k // 2
    padded = np.pad(x, (pad_l, k - 1 - pad_l), mode='constant', constant_values=np.nan)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)       # 전부 NaN 인 창
        out = np.nanmedian(sliding_window_view(padded, k), axis=1)
    out[np.isnan(x)] = np.nan
    return out


def roi_slices(n, angle_min, angle_increment, safety_deg, select_deg):
    """4단계. safety (s0, s1) 절대 인덱스, select 는 safety 배열 기준 상대 (c0, c1). 센서 시야로 잘림."""
    sh = np.deg2rad(safety_deg)
    s0, s1 = angle_window_indices(n, angle_min, angle_increment, -sh, sh)
    ch = np.deg2rad(min(select_deg, safety_deg))
    c0, c1 = angle_window_indices(n, angle_min, angle_increment, -ch, ch)
    c0, c1 = max(c0, s0) - s0, max(min(c1, s1), s0) - s0
    return (s0, s1), (c0, c1)


def preprocess_improved(ranges, cfg, range_max=np.inf):
    """1~3단계 (use_preprocess). 끄면 수업식 값 정리만: nan/0 이하 → 0, inf → max_range, clip."""
    if cfg.use_preprocess:
        r = sanitize(ranges, cfg.min_valid_range, cfg.max_range, range_max)
        r = interp_short_gaps(r, cfg.max_fill_gap)
        return nan_median_filter(r, cfg.median_window)
    r = np.nan_to_num(np.asarray(ranges, dtype=float), nan=0.0, posinf=cfg.max_range, neginf=0.0)
    return np.clip(r, 0.0, cfg.max_range)


# ───────────────────────── improved 5: 끊김점 + disparity extender ─────────────────────────

def find_breakpoints(r, angle_increment, mode='adaptive', threshold=0.3,
                     lambda_deg=10.0, sigma=0.03, ref='near'):
    """이웃 점 (i, i+1) 이 모서리(끊김)인 i 배열. 둘 중 하나라도 NaN 이면 건너뜀 (긴 구멍 ≠ 모서리).

    fixed    : |r_i+1 − r_i| > threshold
    adaptive : 두 점 사이 거리 d > d_max = r_ref·sinΔφ/sin(λ−Δφ) + 3σ
               r_ref = near: min(r_i, r_i+1) / current: r_i+1 (스캔 순서상 현재 점, ForzaETH·UNICORN 방식)
    """
    r = np.asarray(r, dtype=float)
    if r.size < 2:
        return np.zeros(0, int)
    r1, r2 = r[:-1], r[1:]
    ok = np.isfinite(r1) & np.isfinite(r2)
    with np.errstate(invalid='ignore'):
        if mode == 'fixed':
            corner = np.abs(r2 - r1) > threshold
        else:
            dphi = angle_increment
            lam = np.deg2rad(lambda_deg)
            d = np.sqrt(np.maximum(r1 ** 2 + r2 ** 2 - 2.0 * r1 * r2 * np.cos(dphi), 0.0))
            rref = np.fmin(r1, r2) if ref == 'near' else r2
            d_max = rref * np.sin(dphi) / np.sin(lam - dphi) + 3.0 * sigma
            corner = d > d_max
    return np.flatnonzero(ok & corner)


def find_hole_edges(r, max_bridge, threshold=0.3):
    """NaN 구멍을 건너 양끝 유효점 (i, j) 를 비교해 모서리인 쌍만 반환 (i 배열, j 배열, j > i + 1).

    실차 TEA 는 상자 모서리 옆 빔이 연속으로 0 → NaN 이 되어, find_breakpoints(이웃 비교)는 상자–벽 경계를
    건너뛴다. 구멍 길이 ≤ max_bridge 이고 양끝이 모두 유효할 때만 비교 (긴 구멍은 사이에 물체가 숨을 수 있음).
    기준: |r_j − r_i| > threshold (fixed). adaptive 식은 각도가 벌어질수록(구멍이 길수록) d_max 가 커져
    먼 상자(예 2.0 m vs 벽 3.6 m, 구멍 5°)의 모서리를 놓치므로 쓰지 않는다. 기울어진 벽을 모서리로 오인하면
    확장이 더 덮는 쪽(보수적)이다."""
    r = np.asarray(r, dtype=float)
    empty = np.zeros(0, int)
    if r.size < 3:
        return empty, empty
    starts, ends = _runs(np.isnan(r))
    ok = (starts > 0) & (ends < r.size) & ((ends - starts) <= max_bridge)
    i, j = starts[ok] - 1, ends[ok]
    if i.size == 0:
        return empty, empty
    a, b = r[i], r[j]
    with np.errstate(invalid='ignore'):
        keep = np.isfinite(a) & np.isfinite(b) & (np.abs(b - a) > threshold)
    return i[keep], j[keep]


def fill_holes_far(r, i, j):
    """(i, j) 사이 구멍을 양끝 중 먼 값으로 채운 복사본 (bridge_fill). 가까운 쪽은 extend 가 다시 덮는다."""
    out = np.asarray(r, dtype=float).copy()
    for a, b in zip(np.asarray(i), np.asarray(j)):
        out[a + 1:b] = max(out[a], out[b])
    return out


def extend_corners(r, corners, angle_increment, half_width):
    """모서리마다 가까운 쪽 거리 r_near 로 먼 쪽 방향 n = ceil(atan(half_width/r_near)/Δφ) 점을 덮어씀.
    판단은 원본 r, 결과는 복사본. np.fmin 으로 더 가까운 값만 유지 (NaN 은 r_near 로 채워짐 = 보수적)."""
    k = np.asarray(corners, dtype=int)
    return extend_corner_pairs(r, k, k + 1, angle_increment, half_width)


def extend_corner_pairs(r, i, j, angle_increment, half_width):
    """모서리 쌍 (i, j) (j > i, 사이는 NaN 구멍일 수 있음) 마다 가까운 쪽 r_near 로 먼 쪽 n 점을 덮어씀.
    i 쪽이 가까우면 i+1 부터 위로 n 점, j 쪽이 가까우면 j−1 부터 아래로 n 점 (구멍 포함).
    j = i+1 이면 extend_corners 와 같다."""
    r = np.asarray(r, dtype=float)
    out = r.copy()
    if len(i) == 0:
        return out
    i, j = np.asarray(i, dtype=int), np.asarray(j, dtype=int)
    a, b = r[i], r[j]
    near = np.fmin(a, b)
    beams = np.ceil(np.arctan2(half_width, np.maximum(near, 0.05)) / angle_increment).astype(int)
    rising = b > a                       # j 쪽이 멀다 → i+1 부터 위로 덮음
    start = np.where(rising, i + 1, j - beams)
    end = np.where(rising, i + 1 + beams, j)
    idx = np.arange(r.size)
    cover = (idx[None, :] >= start[:, None]) & (idx[None, :] < end[:, None])
    ext = np.where(cover, near[:, None], np.inf).min(axis=0)
    hit = np.isfinite(ext)
    out[hit] = np.fmin(r[hit], ext[hit])
    return out


# ───────────────────────── improved 6: 틈 선택 ─────────────────────────

def gap_threshold_value(sel, cfg):
    """6단계 틈 기준 거리. fixed = gap_threshold.
    relative = max(gap_threshold_min, select 범위 유한값 최대 × gap_threshold_ratio):
    멀리까지 트인 직선에서는 기준이 커져 1 m 너머 상자도 틈에서 빠지고, 커브(보이는 거리 ~2 m)에서는 하한으로 내려감."""
    if cfg.gap_threshold_mode == 'fixed':
        return float(cfg.gap_threshold)
    fin = np.asarray(sel, float)
    fin = fin[np.isfinite(fin)]
    far = float(fin.max()) if fin.size else 0.0
    return max(float(cfg.gap_threshold_min), far * float(cfg.gap_threshold_ratio))


def find_gaps(sel, angle_increment, gap_threshold):
    """틈 = 거리 ≥ gap_threshold 인 점이 연속된 구간. NaN·미만에서 끊김.
    (starts, ends, widths) — 실제 폭[m] = 각도 폭 × 틈 안 최소 거리."""
    sel = np.asarray(sel, dtype=float)
    with np.errstate(invalid='ignore'):
        free = np.isfinite(sel) & (sel >= gap_threshold)
    starts, ends = _runs(free)
    if starts.size == 0:
        return starts, ends, np.zeros(0)
    vals = np.where(free, sel, np.inf)
    mins = np.minimum.reduceat(vals, starts)          # [start_j, start_j+1) 의 최소 = 틈 안 최소
    widths = (ends - starts) * angle_increment * mins
    return starts, ends, widths


def select_gap(starts, ends, widths, min_gap_width):
    """실제 폭 ≥ min_gap_width 인 후보 중 가장 넓은 틈 (start, end). 없으면 None."""
    ok = np.flatnonzero(widths >= min_gap_width)
    if ok.size == 0:
        return None
    j = ok[int(np.argmax(widths[ok]))]
    return int(starts[j]), int(ends[j])


def front_wall_incidence(r, angles, fit_deg, min_points=10):
    """정면 ±fit_deg 안 유효 점에 직선 x = a·y + b 를 맞춰 벽 기울기 atan(a) [rad] (0 = 진행 방향에 수직).
    점이 모자라면 NaN."""
    r = np.asarray(r, float)
    m = (np.abs(angles) <= np.deg2rad(fit_deg)) & np.isfinite(r) & (r > 0)
    if m.sum() < min_points:
        return np.nan
    x, y = r[m] * np.cos(angles[m]), r[m] * np.sin(angles[m])
    if np.ptp(y) < 1e-6:
        return np.nan
    a = np.polyfit(y, x, 1)[0]
    return float(np.arctan(a))


def front_block(sel, sel_angles, front, cfg, pre=None, pre_angles=None):
    """use_front_block: 정면이 막혔을 때만, 정면 ±front_block_half_deg 안에서 거리 < front + front_block_margin 인 점을
    NaN 으로 바꾼 복사본 (틈 찾기 전용). (배열, 동작 여부).
    막힘 = 정면 거리 front < front_block_dist 이고, 정면 ±front_block_fit_deg 점(pre, 확장 전)으로 맞춘 벽이
    진행 방향 수직에서 front_block_max_incidence_deg 이하로 기울어 있음 (pre 를 안 주면 기울기는 안 봄).

    fixed gap_threshold(1.0 m) 에서는 1 m 너머 정면 벽도 틈에 들어가 center 목표가 벽 쪽에 머묾 → 코너에서 늦게 꺾음.
    반원 커브 바깥 벽도 정면 1.1~1.2 m 로 보이지만 비스듬해서(48° 이상) 기울기 조건으로 거름.
    정면 거리 0(모름)이면 동작 안 함. 목표 거리·틈 없을 때 처리는 원래 값(sel)을 씀."""
    if not cfg.use_front_block or not (0.0 < front < cfg.front_block_dist):
        return sel, False
    if pre is not None:
        inc = front_wall_incidence(pre, pre_angles, cfg.front_block_fit_deg)
        if not np.isfinite(inc) or abs(inc) > np.deg2rad(cfg.front_block_max_incidence_deg):
            return sel, False
    with np.errstate(invalid='ignore'):
        drop = (np.abs(sel_angles) <= np.deg2rad(cfg.front_block_half_deg)) & \
               (sel < front + cfg.front_block_margin)
    if not drop.any():
        return sel, False
    out = np.asarray(sel, float).copy()
    out[drop] = np.nan
    return out, True


def side_margins(theta, pts_xy, lookahead):
    """방향 theta(배열 가능) 직선 기준 앞쪽 0<along<lookahead 안 점들의 (왼쪽, 오른쪽) 최소 횡거리."""
    th = np.atleast_1d(theta)[:, None]
    x, y = pts_xy[None, :, 0], pts_xy[None, :, 1]
    along = x * np.cos(th) + y * np.sin(th)
    lat = y * np.cos(th) - x * np.sin(th)
    m = (along > 0.0) & (along < lookahead)
    left = np.where(m & (lat > 0), lat, np.inf).min(axis=1)
    right = np.where(m & (lat < 0), -lat, np.inf).min(axis=1)
    return left, right


def choose_target(g0, g1, sel, mode, sel_angles=None, pts_xy=None, lookahead=1.5):
    """틈 [g0, g1) 안 목표 인덱스 (sel 기준).
    furthest : 가장 먼 점 (동률이면 그 구간 가운데)
    center   : 틈 가운데
    balanced : safety 범위 점들의 좌우 최소 횡거리가 같아지는(= 작은 쪽이 최대인) 방향. 동률이면 가운데 쪽
    """
    if mode == 'furthest':
        return find_best_point(g0, g1, sel, center_ties=True)
    mid = (g0 + g1 - 1) // 2
    if mode == 'center' or pts_xy is None or len(pts_xy) == 0:
        return mid
    # 계산량: 후보 방향은 약 0.5° 간격으로 솎음 (빔 수와 무관)
    step = 1
    if len(sel_angles) > 1:
        step = max(1, int(round(np.deg2rad(0.5) / abs(sel_angles[1] - sel_angles[0]))))
    cand = np.unique(np.r_[np.arange(g0, g1, step), mid])
    left, right = side_margins(sel_angles[cand], pts_xy, lookahead)
    score = np.minimum(left, right)
    if not np.isfinite(score).any():
        return mid
    best = np.flatnonzero(score >= score.max() - 1e-3)
    return int(cand[best[np.argmin(np.abs(cand[best] - mid))]])


# ───────────────────────── improved 한 주기 ─────────────────────────

def compute_drive_improved(ranges, angle_min, angle_increment, cfg, range_max=np.inf,
                           tracker=None, dt=.05, recovery=None):
    ranges = np.asarray(ranges, dtype=float)
    n = ranges.size
    dbg = {'valid_ratio': 1.0, 'ok': False, 'fallback': False}
    inc = angle_increment

    # [4] ROI (use_preprocess 끄면 safety = select 하나)
    safety_deg = cfg.safety_fov_deg if cfg.use_preprocess else cfg.select_fov_deg
    safety_deg = min(safety_deg, cfg.scan_half_fov_deg)          # 차 뒤쪽(±135° 밖) 차단
    select_deg = min(cfg.select_fov_deg, cfg.scan_half_fov_deg)
    (s0, s1), (c0, c1) = roi_slices(n, angle_min, inc, safety_deg, select_deg)
    if s1 <= s0 or c1 <= c0:
        if tracker is not None:
            tracker.reset()
        return 0.0, 0.0, dbg
    # [1~3] (ROI 로 자른 뒤 처리 — 보간·필터 결과는 ROI 경계 바깥 점에 영향 받지 않음)
    roi_raw = ranges[s0:s1]
    with np.errstate(invalid='ignore'):
        dbg['valid_ratio'] = float((np.isfinite(roi_raw) & (roi_raw >= cfg.min_valid_range)
                                    | np.isposinf(roi_raw)).mean())
    pre = preprocess_improved(roi_raw, cfg, range_max)
    valid = np.isfinite(pre) & (pre > 0.0)
    ang = angle_min + inc * np.arange(s0, s1)
    dbg.update(roi=(s0, s1), select=(s0 + c0, s0 + c1), pre=pre)
    if not valid[c0:c1].any():
        if tracker is not None:
            tracker.reset()
        dbg['ext'] = pre
        return 0.0, 0.0, dbg

    # [5] 끊김점 + 확장 (safety 범위)
    hole_i = np.zeros(0, int)
    if cfg.use_disparity:
        bp = (cfg.disparity_mode, cfg.disparity_threshold, cfg.lambda_deg, cfg.sigma, cfg.bp_ref)
        corners = find_breakpoints(pre, inc, *bp)
        ci, cj = corners, corners + 1
        base = pre
        if cfg.hole_mode != 'none':
            hole_i, hole_j = find_hole_edges(pre, cfg.max_bridge, cfg.disparity_threshold)
            ci, cj = np.r_[ci, hole_i], np.r_[cj, hole_j]
            if cfg.hole_mode == 'bridge_fill':
                base = fill_holes_far(pre, hole_i, hole_j)
        ext = extend_corner_pairs(base, ci, cj, inc, cfg.half_width)
    else:
        corners = np.zeros(0, int)
        ext = pre
    dbg.update(ext=ext, breakpoints=s0 + corners, hole_edges=s0 + hole_i)

    # [6] 틈 선택 (select 범위)
    sel = ext[c0:c1]
    sel_ang = ang[c0:c1]
    thr = gap_threshold_value(pre[c0:c1], cfg)        # 최대 거리는 확장 전 값으로 (확장이 먼 점을 덮어 기준이 흔들리지 않게)
    dbg['gap_threshold'] = thr
    fh = np.deg2rad(cfg.front_half_angle_deg)
    fmask = np.abs(ang) <= fh
    fv = pre[fmask & np.isfinite(pre)]
    front = float(np.median(fv)) if fv.size else 0.0
    sel_gap, blocked = front_block(sel, sel_ang, front, cfg, pre, ang)
    dbg['front_block'] = blocked
    starts, ends, widths = find_gaps(sel_gap, inc, thr)
    avoid_sign = recovery.avoid_sign if (cfg.use_reverse_recovery and recovery is not None) else 0
    gap = select_gap(starts, ends, widths, cfg.min_gap_width)
    tracking = cfg.use_gap_stability and tracker is not None
    if tracking:
        gap = tracker.select(starts, ends, widths, sel_ang, cfg, dt, avoid_sign=avoid_sign)
    elif avoid_sign and starts.size:
        ok_idx = np.flatnonzero(widths >= cfg.min_gap_width)
        pref = [int(j) for j in ok_idx
                if 0.5 * (float(sel_ang[starts[j]]) + float(sel_ang[ends[j] - 1])) * avoid_sign <= 0.0]
        if pref:
            j = max(pref, key=lambda idx: widths[idx])
            gap = (int(starts[j]), int(ends[j]))
    if gap is None:
        # 틈 후보가 없으면 디버그를 위해 가장 먼 방향을 기록한다.
        best = find_best_point(0, sel.size, sel, center_ties=True)
        dbg['fallback'] = True
    else:
        if cfg.target_mode == 'balanced':
            # 실제 형상(확장 전) 기준으로 좌우 여유를 맞춤. 확장값을 쓰면 부풀린 상자 반대쪽(벽)으로 쏠림
            # 앞 lookahead 안 점만 의미 있음: 거리 > lookahead+1 m 이면 횡거리 > ~2 m 라 제외 (계산량)
            fin = np.isfinite(pre) & (pre > 0) & (pre <= cfg.balance_lookahead + 1.0)
            pts = np.stack([pre[fin] * np.cos(ang[fin]), pre[fin] * np.sin(ang[fin])], axis=1)
        else:
            pts = None
        best = choose_target(gap[0], gap[1], sel, cfg.target_mode, sel_ang, pts,
                             cfg.balance_lookahead)
        if tracking:
            best = tracker.target_index(best, gap, sel_ang, cfg, dt)
    alpha = float(sel_ang[best])
    tdist = float(sel[best]) if np.isfinite(sel[best]) else cfg.max_range

    max_steer = np.deg2rad(cfg.max_steering_angle_deg)
    if cfg.use_pp_steer:
        steer = pure_pursuit_steer(alpha, tdist, cfg.wheelbase, cfg.pp_lookahead_min,
                                   cfg.pp_lookahead_max, cfg.lidar_offset_x)
    else:
        steer = alpha
    steer = float(np.clip(steer, -max_steer, max_steer))

    # [7] 속도 (측면 거리 = |θ| ≥ side_min_angle 인 점의 LiDAR 거리 − 차폭/2, 전처리 후·확장 전)
    smask = (np.abs(ang) >= np.deg2rad(cfg.side_min_angle_deg)) & np.isfinite(pre) & (pre > 0)
    side = float(pre[smask].min() - cfg.car_width / 2.0) if smask.any() else np.inf
    if gap is None:
        speed = 0.0 if cfg.stop_without_gap or front < cfg.stop_dist else min(cfg.min_speed, cfg.max_speed)
    elif cfg.use_speed_control:
        speed = speed_control(front, steer, cfg, side)
    else:
        speed = speed_baseline(front, steer, cfg)
    speed = float(min(speed, cfg.max_speed))

    dbg.update(ok=gap is not None, front=front, side=side,
               gap=None if gap is None else (s0 + c0 + gap[0], s0 + c0 + gap[1]),
               gap_width=float(widths.max()) if widths.size else 0.0,
               target_index=s0 + c0 + best, alpha=alpha, target_dist=tdist)
    if cfg.use_reverse_recovery and recovery is not None:
        steer, speed, rec_info = recovery.step(steer, speed, dbg, cfg, dt)
        if rec_info['reset_tracker'] and tracker is not None:
            tracker.reset()
        dbg['recovery'] = rec_info
    return steer, speed, dbg


def compute_drive(ranges, angle_min, angle_increment, cfg,
                  range_min=0.0, range_max=np.inf, tracker=None, dt=.05, recovery=None):
    """LaserScan 한 장 → (조향각[rad], 속도[m/s], debug dict). 조향 변화량 제한은 노드에서.

    range_min 은 받기만 함(실차 드라이버 range_min=0.15 와 min_valid_range 가 같음).
    """
    if np.asarray(ranges).size == 0 or angle_increment <= 0.0:
        if tracker is not None:
            tracker.reset()
        if recovery is not None:
            recovery.reset()
        return 0.0, 0.0, {'valid_ratio': 0.0, 'ok': False}
    if cfg.algorithm == 'baseline':
        return compute_drive_baseline(ranges, angle_min, angle_increment, cfg)
    return compute_drive_improved(ranges, angle_min, angle_increment, cfg, range_max,
                                  tracker=tracker, dt=dt, recovery=recovery)


