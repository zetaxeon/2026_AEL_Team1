"""Camera lane follower core: no ROS imports, so it can be tested offline and on recorded bags.

Frame: rear axle, x forward, y left (metres). Steering angle positive = left (ROS REP-103 / Ackermann).

Speed (v2): straight speed on straights, corner speed in corners, chosen BEFORE the corner by also
looking at the far (2.0 m) centreline target. A missing far target counts as "corner ahead".
Speed falls fast (decel) and rises slowly (accel).
"""
import math
import numpy as np
import lane_auto as la

WIDTH_RANGE = (1.00, 1.25)     # both tapes seen: measured inner gap must be plausible (true 1.10 m)
SIDE_AGREE_M = 0.08            # both tapes seen: left-offset and right-offset centres must agree
CONTINUITY_S = 0.2

def target_quality(rec):
    if rec['method'] == 'none': return False, 'no_target'
    why = []
    if rec['method'] == 'both':
        if not (WIDTH_RANGE[0] <= rec['width'] <= WIDTH_RANGE[1]): why.append('width_out_of_range')
        for k in ('from_left', 'from_right'):
            if rec.get(k) is not None and abs(rec[k]) > SIDE_AGREE_M: why.append('sides_disagree')
    return (not why), ';'.join(sorted(set(why)))

def pure_pursuit(x, y, wheelbase):
    """Steering angle (rad) that drives the rear axle along a circle through (x, y)."""
    ld2 = x*x + y*y
    return math.atan(wheelbase * 2.0 * y / ld2)

class LaneFollowerCore:
    def __init__(self, labeler, wheelbase=0.335, radii=(1.5, 1.25, 2.0), speed=0.5, min_speed=0.3,
                 max_steer=0.20, max_jump_m=0.25, smooth=0.5, target_timeout_s=0.3,
                 accel=0.8, decel=3.0, curve_s0=0.05, curve_s1=0.18, far_radius=2.0,
                 corner_radii=None, corner_steer=0.15):
        self.lab = labeler; self.L = wheelbase; self.radii = tuple(radii)
        self.speed, self.min_speed, self.max_steer = speed, min(min_speed, speed), max_steer   # speed = straight speed, min_speed = corner speed
        self.max_jump, self.smooth, self.target_timeout = max_jump_m, smooth, target_timeout_s
        self.accel, self.decel, self.s0, self.s1, self.far_r = accel, decel, curve_s0, curve_s1, far_radius
        self.prev = None; self.prev_t = None; self.last_ok_t = None; self.last_steer = 0.0; self.v = None
        self.pending_reacquisition = None
        # in a corner (|last steer| > corner_steer) try these radii first: a shorter look-ahead cuts the corner less
        # (12/5: 1.5 m in the 90 deg corner after the duct cut inside, then a -8 deg correction = wobble)
        self.corner_radii = tuple(corner_radii) if corner_radii else None; self.corner_steer = corner_steer

    def target_speed(self, steer, det):
        far = det.get(self.far_r)
        ok_far = far is not None and target_quality(far)[0]
        if ok_far:
            far_steer = abs(pure_pursuit(far['x'], far['y'], self.L))
        else:
            # 어두운 직선에서 r=2.0m만 그늘에 가려져도 r=1.5m 양쪽 테이프가 직선(|steer|<0.10)이면 직선 속도 유지
            mid = det.get(1.5)
            ok_mid_both = (mid is not None and mid.get('method') == 'both' and target_quality(mid)[0])
            if ok_mid_both and abs(steer) < 0.10:
                far_steer = abs(steer)
            else:
                far_steer = self.s1   # unseen far = corner ahead
        demand = max(abs(steer), far_steer)
        a = min(1.0, max(0.0, (demand - self.s0) / (self.s1 - self.s0)))
        return self.speed - (self.speed - self.min_speed) * a, far_steer

    def process(self, bgr, t):
        """One image at time t (s). Returns a dict describing the decision for this frame."""
        det = self.lab.label_image(bgr)
        chosen, reasons = None, {}
        # 직선 고속 진동 억제: 직전 조향 < 4.6° 이고 2.0m 원 목표도 직선(< 4.6°)이면
        # r=2.0m 우선 + 직선 스무딩(0.30) 사용. 코너 진입/선회 시에는 기존 1.25m/1.5m + smooth(0.5) 유지.
        far_rec = det.get(2.0)
        far_straight = (
            far_rec is not None and target_quality(far_rec)[0]
            and abs(pure_pursuit(far_rec['x'], far_rec['y'], self.L)) < 0.08
        )
        is_straight = (abs(self.last_steer) < 0.08) and far_straight
        if self.corner_radii and abs(self.last_steer) > self.corner_steer:
            radii = self.corner_radii
        elif is_straight:
            radii = (2.0, 1.5, 1.25)
        else:
            radii = self.radii
        first_ok = None
        for r in radii:
            ok, why = target_quality(det[r])
            if ok:
                if det[r].get('method') == 'both':
                    chosen = (r, det[r]); break
                if first_ok is None:
                    first_ok = (r, det[r])
            else:
                reasons[r] = why
        if chosen is None and first_ok is not None:
            chosen = first_ok
        out = dict(t=t, ok=False, reason='no_valid_target', reasons=reasons, det=det)
        if chosen is None:
            self.pending_reacquisition = None
            return out
        r, rec = chosen; p = np.array([rec['x'], rec['y']])
        elapsed = t - self.prev_t if self.prev_t is not None else None
        if elapsed is not None and elapsed < CONTINUITY_S:
            q = self.prev / np.linalg.norm(self.prev) * r
            # allowed jump grows with time since the last accepted target, so a fast-moving target at a
            # corner entry is not rejected frame after frame against a stale reference
            if np.linalg.norm(p - q) > self.max_jump + 3.0 * elapsed:
                out.update(reason='jump_rejected', r=r, method=rec['method']); return out
            eff_smooth = min(self.smooth, 0.30) if is_straight else self.smooth
            p = eff_smooth * p + (1 - eff_smooth) * q
        elif elapsed is not None and rec['method'] in ('left_only', 'right_only'):
            q = self.prev / np.linalg.norm(self.prev) * r
            # Allow a small margin after a gap without scaling it with elapsed time.
            if np.linalg.norm(p - q) > self.max_jump * 1.25:
                # A lone tape can change sides after a gap. Hold the last accepted
                # target while it is fresh. Once it is stale, require consecutive
                # consistent observations before accepting a large change.
                pending = self.pending_reacquisition
                confirmed = False
                if pending is not None:
                    pending_t, pending_method, pending_point = pending
                    if pending_method == rec['method'] and t - pending_t < self.target_timeout:
                        pending_at_r = pending_point / np.linalg.norm(pending_point) * r
                        confirmed = np.linalg.norm(p - pending_at_r) <= self.max_jump
                if not confirmed:
                    self.pending_reacquisition = (t, rec['method'], p)
                    out.update(reason='reacquire_jump_rejected', r=r, method=rec['method'])
                    return out
        self.pending_reacquisition = None
        dt = 0.05 if self.prev_t is None else min(0.2, max(0.0, t - self.prev_t))
        self.prev, self.prev_t, self.last_ok_t = p, t, t
        steer = float(np.clip(pure_pursuit(p[0], p[1], self.L), -self.max_steer, self.max_steer))
        v_t, far_steer = self.target_speed(steer, det)
        if self.v is None: self.v = self.min_speed
        self.v = min(v_t, self.v + self.accel * dt) if v_t > self.v else max(v_t, self.v - self.decel * dt)
        self.last_steer = steer
        out.update(ok=True, reason='', r=r, method=rec['method'], x=float(p[0]), y=float(p[1]), steer=steer,
                   speed=float(self.v), speed_target=float(v_t), far_steer=float(far_steer))
        return out

    def stale(self, now):
        """True when no valid target arrived within target_timeout: the caller must command a stop."""
        s = self.last_ok_t is None or now - self.last_ok_t > self.target_timeout
        if s: self.v = None          # restart from corner speed after any stop
        return s
