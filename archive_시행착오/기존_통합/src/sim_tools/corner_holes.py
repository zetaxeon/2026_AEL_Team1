#!/usr/bin/env python3
"""실측 bag 에서 모서리 옆 구멍(연속 무효 점) 통계 → eval_gap_follow.py --dropout-mode edge 값 고르기.

  source /opt/ros/humble/setup.bash
  python3 sim_tools/corner_holes.py ~/bags/lidar_box_duct_d0* [--fov 120] [--jump 0.3] [--out sim_tools/results/corner_holes.csv]

정의 (±fov 안, 무효 = 0·inf·nan·range_min 미만)
  - 유효 점만 순서대로 이었을 때 이웃 유효 점 거리 차 > --jump 이면 "모서리" (eval edge 모드·core bridge 와 같은 기준)
  - 그 사이 무효 점 수 = 모서리 구멍 길이 (0 = 구멍 없음)
  - 모서리가 아닌 곳(|Δr| ≤ jump) 의 구멍 = 벽면 구멍
출력: 모서리 수/스캔, 구멍 확률(길이 ≥ 1), 구멍 길이 평균·중앙·90 %·최대 [점·도], 벽면 구멍 비율.
시뮬은 1080점/270° (0.250°/점), TEA 는 1515점/360° (0.238°/점) → 시뮬 점 수 = 각도 / 0.250 으로 환산해 함께 출력.
"""

import argparse
import csv
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scan_holes import read_scans  # noqa: E402

SIM_INC_DEG = 270.0 / 1079.0


def corner_holes(r, ang, fov_deg, rmin, rmax, jump):
    """한 스캔 → (모서리 구멍 길이 배열 [점], 벽면 구멍 길이 배열 [점], ROI 점 수)."""
    roi = np.abs(ang) <= np.deg2rad(fov_deg)
    r = r[roi]
    with np.errstate(invalid='ignore'):
        ok = np.isfinite(r) & (r >= rmin) & (r <= rmax)
    idx = np.flatnonzero(ok)
    if idx.size < 2:
        return np.zeros(0, int), np.zeros(0, int), r.size
    gap = np.diff(idx) - 1                       # 이웃 유효 점 사이 무효 점 수
    dr = np.abs(np.diff(r[idx]))
    corner = dr > jump
    return gap[corner], gap[~corner & (gap > 0)], r.size


def summarize(name, corner_len, wall_len, n_scan, n_pts, inc_deg):
    c = np.asarray(corner_len)
    w = np.asarray(wall_len)
    holes = c[c > 0]
    def q(x, p):
        return float(np.percentile(x, p)) if x.size else float('nan')
    row = dict(
        bag=name, scans=n_scan,
        corners_per_scan=round(c.size / max(n_scan, 1), 2),
        corner_hole_prob=round(holes.size / max(c.size, 1), 3),
        hole_mean=round(float(holes.mean()), 1) if holes.size else '',
        hole_median=q(holes, 50), hole_p90=q(holes, 90),
        hole_max=int(holes.max()) if holes.size else '',
        hole_mean_deg=round(float(holes.mean()) * inc_deg, 2) if holes.size else '',
        hole_mean_sim_pts=round(float(holes.mean()) * inc_deg / SIM_INC_DEG, 1) if holes.size else '',
        hole_p90_sim_pts=round(q(holes, 90) * inc_deg / SIM_INC_DEG, 1) if holes.size else '',
        wall_holes_per_scan=round(w.size / max(n_scan, 1), 2),
        wall_hole_pts_frac=round(float(w.sum()) / max(n_pts, 1), 3),
        wall_hole_mean=round(float(w.mean()), 1) if w.size else '',
    )
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--topic', default='/scan')
    ap.add_argument('--fov', type=float, default=120.0)
    ap.add_argument('--min-valid', type=float, default=0.15)
    ap.add_argument('--jump', type=float, default=0.3, help='[m] 모서리 기준 (eval EDGE_JUMP, core disparity_threshold)')
    ap.add_argument('--out', default=None)
    a = ap.parse_args()

    bags = sorted({p for b in a.bags for p in glob.glob(os.path.expanduser(b))})
    rows, all_c, all_w, tot_s, tot_p, inc_deg = [], [], [], 0, 0, None
    for bag in bags:
        cs, ws, ns, npts = [], [], 0, 0
        for sc in read_scans(bag, a.topic):
            r = np.asarray(sc.ranges, float)
            ang = sc.angle_min + sc.angle_increment * np.arange(r.size)
            c, w, n = corner_holes(r, ang, a.fov, max(a.min_valid, sc.range_min), sc.range_max, a.jump)
            cs.append(c); ws.append(w); ns += 1; npts += n
            inc_deg = np.rad2deg(sc.angle_increment)
        if ns == 0:
            print(f'{bag}: {a.topic} 없음, 건너뜀')
            continue
        c, w = np.concatenate(cs), np.concatenate(ws)
        rows.append(summarize(os.path.basename(bag.rstrip('/')), c, w, ns, npts, inc_deg))
        all_c.append(c); all_w.append(w); tot_s += ns; tot_p += npts
    rows.append(summarize('ALL', np.concatenate(all_c), np.concatenate(all_w), tot_s, tot_p, inc_deg))

    keys = list(rows[0].keys())
    print(' '.join(f'{k}' for k in keys))
    for r in rows:
        print(' '.join(str(r[k]) for k in keys))
    if a.out:
        os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
        with open(a.out, 'w', newline='') as f:
            wr = csv.DictWriter(f, fieldnames=keys)
            wr.writeheader()
            wr.writerows(rows)
        print('→', a.out)


if __name__ == '__main__':
    main()
