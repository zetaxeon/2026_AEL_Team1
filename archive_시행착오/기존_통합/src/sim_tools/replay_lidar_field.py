"""Replay the November 25 field gap decisions from rosbag without publishing ROS messages."""

import argparse
from dataclasses import replace
import math
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view
import yaml

from analyze_car_bag import read_bag

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'gap_follow'))
import gap_follow.core as core  # noqa: E402


def field_config():
    params = {}
    for filename in ('params.yaml', 'gap_safe.yaml', 'car_first_run.yaml'):
        path = REPO / 'team1_bringup' / 'config' / filename
        params.update(yaml.safe_load(path.read_text())['gap_follow']['ros__parameters'])
    params.update(select_fov_deg=45.0, min_speed=0.15, max_speed=0.25, stop_without_gap=True)
    return core.GapFollowConfig.from_dict(params).validate()


def front_face_edges(raw, angles, range_min, range_max):
    valid = (np.isfinite(raw) & (raw >= range_min) & (raw <= range_max)
             & (np.abs(angles) <= math.radians(40)))
    ranges = np.where(valid, raw, np.nan)
    x, y = ranges * np.cos(angles), ranges * np.sin(angles)
    for side in (-1, 1):
        lateral = side * y
        visible = valid & (x >= .28) & (x <= 1.45) & (lateral >= .065) & (lateral <= .46)
        starts = np.flatnonzero(visible)
        best = None
        for width in (17, 25, 33):
            allowed = starts[starts + width <= len(raw)]
            if not allowed.size:
                continue
            windows = sliding_window_view(visible, width)[allowed]
            enough = windows.sum(axis=1) >= width - 3
            allowed, windows = allowed[enough], windows[enough]
            if not allowed.size:
                continue
            x_window = sliding_window_view(x, width)[allowed]
            y_window = sliding_window_view(lateral, width)[allowed]
            dx = np.where(windows, x_window, -np.inf).max(axis=1) - np.where(windows, x_window, np.inf).min(axis=1)
            dy = np.where(windows, y_window, -np.inf).max(axis=1) - np.where(windows, y_window, np.inf).min(axis=1)
            transverse = (dy >= .060) & (dx <= .060) & (dy >= 1.3 * dx)
            for start, window in zip(allowed[transverse], windows[transverse]):
                indices = start + np.flatnonzero(window)
                edge = indices[np.argmin(lateral[indices])]
                result = x[edge], lateral[edge], int(edge)
                if best is None or result[:2] < best[:2]:
                    best = result
        if best is not None:
            index = best[2]
            yield index, float(x[index]), float(y[index])


def gap_decisions(scan, primary, fallback):
    raw = np.asarray(scan.ranges, dtype=float)
    amin, increment = scan.angle_min, scan.angle_increment
    if not raw.size or increment <= 0.0:
        return False, False
    angles = amin + increment * np.arange(raw.size)
    faces = tuple(front_face_edges(raw, angles, scan.range_min, scan.range_max))
    (start, _), _ = core.roi_slices(raw.size, amin, increment, primary.safety_fov_deg, primary.select_fov_deg)
    extend = core.extend_corners

    def extend_with_observed_faces(ranges, corners, step, half_width):
        result = extend(ranges, corners, step, half_width)
        for index, x, y in faces:
            local = index - start
            distance = math.hypot(x, y)
            if not 0 <= local < len(ranges) or distance >= primary.gap_threshold:
                continue
            reach = math.ceil(math.atan2(half_width, distance) / step)
            inward = (slice(max(0, local - reach), local) if y > 0
                      else slice(local + 1, min(len(result), local + reach + 1)))
            result[inward] = np.minimum(result[inward], distance)
        return result

    with patch.object(core, 'extend_corners', extend_with_observed_faces):
        _, speed, debug = core.compute_drive(raw, amin, increment, primary, scan.range_min, scan.range_max)
        baseline = debug['ok'] and speed > 0
        if baseline:
            return True, True
        _, speed, debug = core.compute_drive(raw, amin, increment, fallback, scan.range_min, scan.range_max)

    gap = debug.get('gap')
    if gap is None or speed <= 0:
        return False, False
    first, last = gap
    sample = raw[first:last]
    measured = (np.isfinite(sample) & (sample >= max(scan.range_min, fallback.gap_threshold))
                & (sample <= scan.range_max))
    return False, bool(sample.size and measured.mean() >= .65)


def report(label, decisions):
    count = len(decisions)
    if not count:
        return 0
    original = sum(previous for previous, _ in decisions)
    revised = sum(candidate for _, candidate in decisions)
    print(f'  {label}: valid forward decisions {original}/{count} → {revised}/{count}')
    return revised


def analyze_bag(path, primary, fallback):
    data = read_bag(str(path), ('/scan', '/drive_auto'))
    if not data['/scan']:
        raise ValueError(f'{path}: no /scan messages')
    analyzed = [(stamp, gap_decisions(scan, primary, fallback)) for stamp, scan in data['/scan']]
    print(path)
    forward_decisions = report('all scans', [decision for _, decision in analyzed])
    forward = [stamp for stamp, msg in data['/drive_auto'] if msg.drive.speed > .01]
    if forward:
        start = forward[0]
        stop = next((stamp for stamp, msg in data['/drive_auto']
                     if stamp > forward[-1] and msg.drive.speed == 0.0), None)
        if stop is not None:
            report('forward command interval', [decision for stamp, decision in analyzed if start <= stamp < stop])
            report('within 0.4 s of stop', [decision for stamp, decision in analyzed if abs(stamp - stop) <= .40])
    return forward_decisions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', nargs='+', type=Path)
    parser.add_argument('--expect-blocked', action='store_true', help='Fail if any replayed scan permits a forward decision')
    args = parser.parse_args()
    primary = field_config()
    fallback = replace(primary, max_fill_gap=12)
    outcomes = [analyze_bag(path, primary, fallback) for path in args.bags]
    return int(args.expect_blocked and any(outcomes))


if __name__ == '__main__':
    raise SystemExit(main())
