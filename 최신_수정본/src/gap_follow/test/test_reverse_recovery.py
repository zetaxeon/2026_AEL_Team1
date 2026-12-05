import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gap_follow.core import GapFollowConfig, compute_drive
from gap_follow.gap_stability import GapTracker
from gap_follow.reverse_recovery import ReverseRecovery


def _scan_with_gaps(angles, open_intervals, bg=0.5, open_dist=3.0):
    ranges = np.full(angles.size, bg, dtype=float)
    for lo_deg, hi_deg in open_intervals:
        mask = (angles >= math.radians(lo_deg)) & (angles <= math.radians(hi_deg))
        ranges[mask] = open_dist
    return ranges


class TestReverseRecovery(unittest.TestCase):
    def setUp(self):
        self.angles = np.deg2rad(np.arange(-90, 91, dtype=float))
        self.amin = float(self.angles[0])
        self.ainc = float(self.angles[1] - self.angles[0])

    def _cfg(self, **kw):
        base = dict(
            use_gap_stability=True,
            use_disparity=False,
            stop_without_gap=True,
            use_reverse_recovery=True,
            reverse_trigger_s=0.5,
            reverse_speed=0.4,
            reverse_distance=0.5,
            reverse_max_s=2.0,
            reverse_avoid_s=1.5,
            reverse_max_attempts=2,
            gap_threshold=1.5,
        )
        base.update(kw)
        return GapFollowConfig(**base).validate()

    def test_disabled_by_default_never_reverses(self):
        cfg = self._cfg(use_reverse_recovery=False)
        tracker, rec = GapTracker(), ReverseRecovery()
        blocked = np.full(self.angles.size, 0.4)
        for _ in range(30):
            _, speed, dbg = compute_drive(
                blocked, self.amin, self.ainc, cfg, tracker=tracker, dt=0.05, recovery=rec
            )
            self.assertGreaterEqual(speed, 0.0)
            self.assertNotIn('recovery', dbg)

    def test_brief_blockage_does_not_trigger_reverse(self):
        cfg = self._cfg()
        rec = ReverseRecovery()
        for _ in range(8):  # 0.4s < 0.5s trigger
            _, speed, info = rec.step(0.0, 0.0, {'ok': False, 'front': 0.8, 'alpha': 0.0}, cfg, 0.05)
            self.assertEqual(info['phase'], 'idle')
            self.assertEqual(speed, 0.0)
        # Gap returns -> resets blocked timer
        _, speed, info = rec.step(0.1, 1.0, {'ok': True, 'front': 2.5, 'alpha': 0.2}, cfg, 0.05)
        self.assertEqual(info['phase'], 'idle')
        self.assertEqual(speed, 1.0)
        self.assertEqual(rec.blocked_age, 0.0)

    def test_replays_forward_steering_history_in_reverse_order(self):
        cfg = self._cfg(reverse_distance=0.5, reverse_speed=0.4)
        rec = ReverseRecovery()
        # Drive forward: 0.30m at +0.10 rad, then 0.20m at +0.25 rad
        for _ in range(6):  # 6 * 1.0 * 0.05 = 0.30m
            rec.step(0.10, 1.0, {'ok': True, 'front': 3.0, 'alpha': 0.20}, cfg, 0.05)
        for _ in range(4):  # 4 * 1.0 * 0.05 = 0.20m
            rec.step(0.25, 1.0, {'ok': True, 'front': 3.0, 'alpha': 0.30}, cfg, 0.05)

        # Trigger blockage for 0.5s
        for _ in range(10):
            rec.step(0.0, 0.0, {'ok': False, 'front': 0.5, 'alpha': 0.0}, cfg, 0.05)
        self.assertEqual(rec.phase, 'pause_before')

        # Settle pause (0.15s = 3 steps)
        for _ in range(3):
            _, speed, _ = rec.step(0.0, 0.0, {'ok': False, 'front': 0.5, 'alpha': 0.0}, cfg, 0.05)
            self.assertEqual(speed, 0.0)
        self.assertEqual(rec.phase, 'reversing')

        # Reverse should replay +0.25 rad first, then +0.10 rad
        rev_steers = []
        while rec.phase == 'reversing':
            steer, speed, _ = rec.step(0.0, 0.0, {'ok': False, 'front': 0.5, 'alpha': 0.0}, cfg, 0.05)
            if rec.phase == 'reversing':
                self.assertAlmostEqual(speed, -0.4)
                rev_steers.append(steer)

        self.assertGreater(len(rev_steers), 5)
        self.assertAlmostEqual(rev_steers[0], 0.25, places=3)
        self.assertAlmostEqual(rev_steers[-1], 0.10, places=3)
        self.assertEqual(rec.phase, 'pause_after')

    def test_after_reverse_prefers_alternative_gap_side(self):
        cfg = self._cfg(reverse_distance=0.2, reverse_speed=0.4, reverse_avoid_s=1.5)
        tracker, rec = GapTracker(), ReverseRecovery()

        # 1) Drive toward left (+) gap
        left_scan = _scan_with_gaps(self.angles, [(15, 45)])
        for _ in range(10):
            compute_drive(left_scan, self.amin, self.ainc, cfg, tracker=tracker, dt=0.05, recovery=rec)
        self.assertEqual(rec.last_choice_sign, 1)

        # 2) Suddenly blocked -> trigger -> pause -> reverse -> pause_after -> idle with avoid_sign=+1
        blocked = np.full(self.angles.size, 0.4)
        saw_reverse = False
        for _ in range(40):
            _, speed, dbg = compute_drive(
                blocked, self.amin, self.ainc, cfg, tracker=tracker, dt=0.05, recovery=rec
            )
            if speed < 0.0:
                saw_reverse = True
            if saw_reverse and rec.phase == 'idle':
                break
        self.assertTrue(saw_reverse)
        self.assertEqual(rec.phase, 'idle')
        self.assertEqual(rec.avoid_sign, 1)

        # 3) Both left (+, wider) and right (-, narrower but valid) gaps appear -> must choose right (-)
        both_scan = _scan_with_gaps(self.angles, [(15, 55), (-40, -15)])
        steer, speed, dbg = compute_drive(
            both_scan, self.amin, self.ainc, cfg, tracker=tracker, dt=0.05, recovery=rec
        )
        self.assertTrue(dbg['ok'])
        self.assertLess(dbg['alpha'], 0.0)
        self.assertLess(steer, 0.0)
        self.assertGreater(speed, 0.0)

    def test_avoid_sign_falls_back_when_only_same_side_gap_exists(self):
        cfg = self._cfg()
        tracker = GapTracker()
        starts = np.array([105])
        ends = np.array([135])
        widths = np.array([1.2])
        gap = tracker.select(starts, ends, widths, self.angles, cfg, 0.05, avoid_sign=1)
        self.assertEqual(gap, (105, 135))

    def test_max_attempts_stops_further_reversing(self):
        cfg = self._cfg(reverse_distance=0.2, reverse_speed=0.4, reverse_max_attempts=2)
        rec = ReverseRecovery()
        reverse_entries = 0
        prev_phase = 'idle'
        for _ in range(120):
            _, speed, info = rec.step(0.0, 0.0, {'ok': False, 'front': 0.4, 'alpha': 0.0}, cfg, 0.05)
            if info['phase'] == 'reversing' and prev_phase != 'reversing':
                reverse_entries += 1
            prev_phase = info['phase']
        self.assertEqual(reverse_entries, 2)
        self.assertEqual(rec.phase, 'idle')
        self.assertEqual(speed, 0.0)

    def test_invalid_reverse_parameters_rejected(self):
        for field, bad in [
            ('use_reverse_recovery', 1),
            ('reverse_trigger_s', 0.05),
            ('reverse_speed', 1.5),
            ('reverse_distance', 2.0),
            ('reverse_max_s', 0.1),
            ('reverse_avoid_s', -0.1),
            ('reverse_max_attempts', 0),
            ('reverse_max_attempts', True),
        ]:
            with self.subTest(field=field, bad=bad):
                with self.assertRaises(ValueError):
                    GapFollowConfig(**{field: bad}).validate()


if __name__ == '__main__':
    unittest.main()
