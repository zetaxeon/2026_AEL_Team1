#!/usr/bin/env python3
"""실측 bag 의 LaserScan 에서 무효 점(0·inf·nan·range_min 미만) 연속 구간(구멍) 길이 분포.

  source /opt/ros/humble/setup.bash
  python3 sim_tools/scan_holes.py ~/bags/duct_0 [--topic /scan] [--fov 120] [--out sim_tools/results/holes_duct_0.csv]

- 각도 범위 ±fov[deg] (정면 기준, angle_min/angle_increment 로 계산) 안에서만 셈. TEA 뒤 60° 사각은 기본 ±120° 밖
- 출력: 유효 점 비율, 구멍 길이 히스토그램(1, 2, 3, 4, 5, 6~10, 11~20, 21+ 점), 구멍 길이 평균·최대,
  스캔마다 같은 인덱스가 빠지는지(grid 패턴) 확인용 인덱스별 누락 빈도 상위
- 결과로 eval_gap_follow.py --dropout-mode random|burst|grid, --dropout-burst 를 고르고,
  core.max_fill_gap(지금 5) 이 실제 구멍 길이를 얼마나 덮는지 확인
"""

import argparse
import csv
import os

import numpy as np

BINS = [(1, 1), (2, 2), (3, 3), (4, 4), (5, 5), (6, 10), (11, 20), (21, 10 ** 9)]


def read_scans(bag, topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    reader = rosbag2_py.SequentialReader()
    storage = 'mcap' if any(f.endswith('.mcap') for f in os.listdir(bag)) else 'sqlite3'
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    while reader.has_next():
        _, data, _ = reader.read_next()
        yield deserialize_message(data, LaserScan)


def hole_lengths(bad):
    padded = np.concatenate(([0], bad.astype(np.int8), [0]))
    d = np.diff(padded)
    return np.flatnonzero(d == -1) - np.flatnonzero(d == 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--topic', default='/scan')
    ap.add_argument('--fov', type=float, default=120.0, help='±[deg] 이 범위 안만 셈')
    ap.add_argument('--min-valid', type=float, default=0.15, help='[m] 이보다 가까우면 무효')
    ap.add_argument('--out', default=None, help='히스토그램 csv')
    a = ap.parse_args()

    lengths, n_pts, n_bad, n_scan = [], 0, 0, 0
    per_index = None
    for sc in read_scans(os.path.expanduser(a.bag), a.topic):
        r = np.asarray(sc.ranges, float)
        ang = sc.angle_min + sc.angle_increment * np.arange(r.size)
        roi = np.abs(ang) <= np.deg2rad(a.fov)
        rmin = max(a.min_valid, sc.range_min)
        with np.errstate(invalid='ignore'):
            bad = ~np.isfinite(r) | (r < rmin) | (r > sc.range_max)
        bad = bad[roi]
        lengths.append(hole_lengths(bad))
        n_pts += bad.size
        n_bad += int(bad.sum())
        n_scan += 1
        per_index = bad.astype(int) if per_index is None or per_index.size != bad.size else per_index + bad
    if n_scan == 0:
        raise SystemExit(f'{a.topic} 메시지 없음')
    L = np.concatenate(lengths) if lengths else np.zeros(0, int)
    print(f'스캔 {n_scan}개, ±{a.fov:.0f}° 안 점 {n_pts // n_scan}개/스캔, 유효 비율 {1 - n_bad / n_pts:.3f}')
    print(f'구멍 {L.size}개 ({L.size / n_scan:.1f}/스캔), 길이 평균 {L.mean() if L.size else 0:.2f} 최대 {L.max() if L.size else 0}')
    rows = []
    for lo, hi in BINS:
        k = int(((L >= lo) & (L <= hi)).sum())
        pts = int(L[(L >= lo) & (L <= hi)].sum())
        label = f'{lo}' if lo == hi else (f'{lo}+' if hi > 10 ** 6 else f'{lo}-{hi}')
        rows.append(dict(length=label, holes=k, hole_frac=round(k / max(L.size, 1), 4),
                         point_frac=round(pts / max(n_bad, 1), 4)))
        print(f'  길이 {label:>6}: 구멍 {k:6d} ({k / max(L.size, 1):6.1%})  누락 점 중 {pts / max(n_bad, 1):6.1%}')
    covered = L[L <= 5].sum() / max(n_bad, 1)
    print(f'max_fill_gap=5 로 보간되는 누락 점 비율 ≈ {covered:.1%} (가장자리 구멍 제외 전)')
    if per_index is not None:
        f = per_index / n_scan
        top = np.argsort(f)[::-1][:10]
        print('인덱스별 누락 빈도 상위 10 (1.0 에 가까우면 매 스캔 같은 각도가 빠짐 = grid 패턴):',
              ' '.join(f'{f[i]:.2f}' for i in top))
    if a.out:
        with open(a.out, 'w', newline='') as fo:
            w = csv.DictWriter(fo, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print('→', a.out)


if __name__ == '__main__':
    main()
