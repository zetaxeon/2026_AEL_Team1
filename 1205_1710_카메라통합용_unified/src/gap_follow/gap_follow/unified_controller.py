"""Single state owner: tracked gap/target plus last-direction fallback."""
import numpy as np
from gap_follow.core import compute_drive
from gap_follow.gap_stability import GapTracker


class UnifiedController:
    def __init__(self):
        self.reset()

    def reset(self):
        self.last_supported = None
        self.tracker = GapTracker()

    def compute(self, ranges, angle_min, angle_increment, cfg, dt=.05, **kwargs):
        steer, speed, dbg = compute_drive(ranges, angle_min, angle_increment, cfg, tracker=self.tracker, dt=dt, **kwargs)
        pre = np.asarray(dbg.get('pre', []), float)
        if not np.any(np.isfinite(pre) & (pre > 0)):
            # A scan dropout is not a remembered free passage.
            self.reset()
            return steer, speed, dbg
        if not cfg.hold_gap_direction:
            self.last_supported = None
            return steer, speed, dbg
        supported = dbg['ok'] or dbg.get('fallback_candidate') is not None
        if supported:
            self.last_supported = (steer, dbg['alpha'], dbg['target_dist'])
        elif self.last_supported is not None:
            steer, alpha, distance = self.last_supported
            dbg.update(alpha=alpha, target_dist=distance, target_index=None,
                       held_direction=True)
            # Keep the current scan's speed / existing front stop unchanged.
        return steer, speed, dbg
