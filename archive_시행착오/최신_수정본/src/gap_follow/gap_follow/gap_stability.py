"""Track a feasible gap; never smooth a target through a blocked gap."""
import math
import numpy as np


class GapTracker:
    def __init__(self):
        self.reset()

    def reset(self):
        self.target = None
        self.bounds = None
        self.pending = None
        self.pending_age = 0.
        self.switched = False
        self.turn_sign = 0
        self.reverse_age = 0.
        self.reverse_sign = 0
        self.straight_age = 0.

    @staticmethod
    def overlap(a, b):
        return max(0., min(a[1], b[1]) - max(a[0], b[0]))

    def select(self, starts, ends, widths, angles, cfg, dt, avoid_sign=0):
        self.switched = False
        valid = np.flatnonzero(widths >= cfg.min_gap_width)
        if not len(valid):
            self.reset()
            return None
        bounds = {int(j): (float(angles[starts[j]]), float(angles[ends[j]-1])) for j in valid}
        if avoid_sign:
            preferred = [int(j) for j in valid if np.mean(bounds[int(j)]) * avoid_sign <= 0.]
            if preferred:
                chosen = max(preferred, key=lambda j: widths[j])
                self.pending = None
                self.pending_age = 0.
                self.reverse_age = 0.
                self.reverse_sign = 0
                self.diagnostics = {"chosen_width":float(widths[chosen]), "largest_width":float(widths[int(valid[np.argmax(widths[valid])])]), "all_widths":[float(widths[j]) for j in valid]}
                self.bounds = bounds[chosen]
                return int(starts[chosen]), int(ends[chosen])
        widest = int(valid[np.argmax(widths[valid])])
        chosen = widest
        if self.target is not None and self.bounds is not None:
            # Retain only a substantially overlapping current, traversable gap.
            matches = [int(j) for j in valid if self.overlap(bounds[int(j)], self.bounds) >
                       .25 * min(self.bounds[1]-self.bounds[0], bounds[int(j)][1]-bounds[int(j)][0])]
            if matches:
                chosen = min(matches, key=lambda j: abs(np.clip(self.target, *bounds[j])-self.target))
                if widest != chosen and widths[widest] > widths[chosen] * cfg.gap_switch_width_ratio:
                    contender = bounds[widest]
                    if self.pending is not None and self.overlap(self.pending, contender) > 0:
                        self.pending_age += dt
                    else:
                        self.pending_age = dt
                    self.pending = contender
                    if self.pending_age >= cfg.gap_switch_hold_s:
                        chosen = widest
                        self.pending = None
                        self.pending_age = 0.
                        self.switched = True
                else:
                    self.pending = None
                    self.pending_age = 0.
            else:
                # The old route disappeared. Prefer a nearby feasible route,
                # but do not postpone obstacle avoidance to satisfy a timer.
                score = [widths[j] / (1. + abs(np.mean(bounds[int(j)])-self.target)/math.radians(30)) for j in valid]
                chosen = int(valid[np.argmax(score)])
                self.pending = None
                self.pending_age = 0.
                self.switched = True
        center = float(np.mean(bounds[chosen]))
        sign = int(np.sign(center))
        alternatives = [int(j) for j in valid
                        if np.mean(bounds[int(j)]) * self.turn_sign > 0
                        and widths[j] * cfg.gap_switch_width_ratio >= widths[chosen]]
        if (self.turn_sign and sign == -self.turn_sign
                and abs(center) < math.radians(cfg.gap_reverse_small_deg)
                and alternatives):
            self.reverse_age = self.reverse_age + dt if self.reverse_sign == sign else dt
            self.reverse_sign = sign
            if self.reverse_age < cfg.gap_reverse_confirm_s:
                chosen = min(alternatives, key=lambda j: abs(np.clip(self.target, *bounds[j])-self.target))
        else:
            self.reverse_age = 0.
            self.reverse_sign = 0
        self.diagnostics = {"chosen_width":float(widths[chosen]), "largest_width":float(widths[widest]), "all_widths":[float(widths[j]) for j in valid]}
        self.bounds = bounds[chosen]
        return int(starts[chosen]), int(ends[chosen])

    def target_index(self, desired, gap, angles, cfg, dt):
        start, end = gap
        # Keep the target inside the central half of CURRENT free space.
        # Projection is immediate when the old target is no longer feasible.
        quarter = .25 * max(0, end-start-1)
        lo, hi = start+quarter, end-1-quarter
        desired_angle = float(angles[desired])
        if self.target is not None:
            gain = -math.expm1(-dt/cfg.gap_target_tau_s)
            desired_angle = self.target + gain*(desired_angle-self.target)
        candidate = float(np.interp(desired_angle, angles, np.arange(len(angles))))
        index = int(np.clip(round(np.clip(candidate, lo, hi)), start, end-1))
        self.target = float(angles[index])
        if abs(self.target) > math.radians(6.):
            self.turn_sign = int(np.sign(self.target))
            self.straight_age = 0.
        else:
            self.straight_age += max(0., dt)
            if self.straight_age + 1e-9 >= cfg.gap_straight_release_s:
                self.turn_sign = 0
                self.reverse_sign = 0
                self.reverse_age = 0.
        return index
