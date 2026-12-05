"""Conservative reverse-and-reroute recovery for Gap Follow.

Replays the recent forward steering history in reverse so the car backs out
along the path it just traversed, then temporarily prefers a gap on a
different side from the blocked choice.
"""
import math
import numpy as np


MAX_HISTORY_DIST_M = 2.0
PAUSE_SETTLE_S = 0.15
ATTEMPT_RESET_DRIVE_S = 3.0


class ReverseRecovery:
    def __init__(self):
        self.reset()

    def reset(self):
        self.phase = 'idle'
        self.history = []          # list of [steer_rad, dist_m]
        self.history_dist = 0.0
        self.blocked_age = 0.0
        self.good_drive_age = 0.0
        self.phase_age = 0.0
        self.reversed_dist = 0.0
        self.reverse_elapsed = 0.0
        self.attempts = 0
        self.last_choice_sign = 0
        self.blocked_sign = 0
        self.avoid_sign = 0
        self.avoid_remaining_s = 0.0
        self.last_steer = 0.0
        self.had_history = False

    def _info(self, reset_tracker=False):
        return {
            'phase': self.phase,
            'attempts': self.attempts,
            'avoid_sign': self.avoid_sign,
            'avoid_remaining_s': self.avoid_remaining_s,
            'reversed_dist': self.reversed_dist,
            'reset_tracker': reset_tracker,
        }

    def _record_forward(self, steer, speed, dt, alpha):
        if abs(alpha) > math.radians(6.0):
            self.last_choice_sign = int(np.sign(alpha))
        elif abs(steer) > math.radians(3.0):
            self.last_choice_sign = int(np.sign(steer))
        if speed <= 0.05 or dt <= 0.0:
            return
        dist = float(speed * dt)
        self.history.append([float(steer), dist])
        self.history_dist += dist
        while self.history and self.history_dist > MAX_HISTORY_DIST_M:
            excess = self.history_dist - MAX_HISTORY_DIST_M
            if self.history[0][1] <= excess + 1e-12:
                self.history_dist -= self.history.pop(0)[1]
            else:
                self.history[0][1] -= excess
                self.history_dist -= excess
                break

    def _pop_reverse_steer(self, step_dist):
        if not self.history or step_dist <= 0.0:
            return self.last_steer
        remain = step_dist
        weighted = 0.0
        consumed = 0.0
        while self.history and remain > 1e-12:
            seg = self.history[-1]
            take = min(seg[1], remain)
            weighted += seg[0] * take
            consumed += take
            seg[1] -= take
            self.history_dist = max(0.0, self.history_dist - take)
            remain -= take
            if seg[1] <= 1e-12:
                self.history.pop()
        if consumed > 1e-12:
            return weighted / consumed
        return self.last_steer

    def step(self, steer, speed, dbg, cfg, dt):
        dt = max(0.0, float(dt))
        ok = bool(dbg.get('ok', False))
        front = float(dbg.get('front', 0.0))
        alpha = float(dbg.get('alpha', 0.0))
        max_steer = math.radians(cfg.max_steering_angle_deg)
        blocked = (not ok) or (0.0 < front < cfg.stop_dist)

        if self.phase == 'idle':
            if self.avoid_remaining_s > 0.0:
                self.avoid_remaining_s = max(0.0, self.avoid_remaining_s - dt)
                if self.avoid_remaining_s <= 1e-9:
                    self.avoid_remaining_s = 0.0
                    self.avoid_sign = 0

            if not blocked:
                self.blocked_age = 0.0
                self._record_forward(steer, speed, dt, alpha)
                if speed > 0.05:
                    self.good_drive_age += dt
                    if self.good_drive_age + 1e-9 >= ATTEMPT_RESET_DRIVE_S:
                        self.attempts = 0
                return steer, speed, self._info()

            self.good_drive_age = 0.0
            self.blocked_age += dt
            if self.blocked_age + 1e-9 >= cfg.reverse_trigger_s:
                if self.attempts < cfg.reverse_max_attempts:
                    self.phase = 'pause_before'
                    self.phase_age = 0.0
                    self.attempts += 1
                    self.reversed_dist = 0.0
                    self.reverse_elapsed = 0.0
                    self.blocked_sign = self.last_choice_sign
                    self.had_history = bool(self.history)
                    self.last_steer = self.history[-1][0] if self.history else 0.0
                    return float(np.clip(self.last_steer, -max_steer, max_steer)), 0.0, self._info()
                return 0.0, 0.0, self._info()
            return steer, speed, self._info()

        if self.phase == 'pause_before':
            if ok and front >= cfg.front_stop_distance:
                self.phase = 'idle'
                self.phase_age = 0.0
                self.blocked_age = 0.0
                self.attempts = max(0, self.attempts - 1)
                return steer, speed, self._info()
            self.phase_age += dt
            if self.phase_age + 1e-9 >= PAUSE_SETTLE_S:
                self.phase = 'reversing'
                self.phase_age = 0.0
            return float(np.clip(self.last_steer, -max_steer, max_steer)), 0.0, self._info()

        if self.phase == 'reversing':
            step_dist = float(cfg.reverse_speed) * dt
            rev_steer = float(np.clip(self._pop_reverse_steer(step_dist), -max_steer, max_steer))
            self.last_steer = rev_steer
            self.reversed_dist += step_dist
            self.reverse_elapsed += dt
            done = (
                self.reversed_dist + 1e-9 >= cfg.reverse_distance
                or self.reverse_elapsed + 1e-9 >= cfg.reverse_max_s
                or (self.had_history and not self.history)
            )
            if done:
                self.phase = 'pause_after'
                self.phase_age = 0.0
                return rev_steer, 0.0, self._info()
            return rev_steer, -float(cfg.reverse_speed), self._info()

        # pause_after
        self.phase_age += dt
        if self.phase_age + 1e-9 >= PAUSE_SETTLE_S:
            self.phase = 'idle'
            self.phase_age = 0.0
            self.blocked_age = 0.0
            self.avoid_sign = self.blocked_sign
            self.avoid_remaining_s = float(cfg.reverse_avoid_s) if self.blocked_sign != 0 else 0.0
            return 0.0, 0.0, self._info(reset_tracker=True)
        return 0.0, 0.0, self._info()
