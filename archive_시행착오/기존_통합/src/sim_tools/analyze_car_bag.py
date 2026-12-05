#!/usr/bin/env python3
"""실차 bag 분석 (docs/car_day_checklist.md 3·6·7단계). 맵 없이 /scan 만으로 계산.

  source /opt/ros/humble/setup.bash
  python3 sim_tools/analyze_car_bag.py ~/bags/exp2a_*            # 여러 bag (이름순)
  python3 sim_tools/analyze_car_bag.py ~/bags/exp2c_* --out sim_tools/results/car1123

bag 마다 한 줄 요약 + (--out 이면) <out>/<bag>_timeline.csv, <out>/summary.csv.

지표
  - 최소 여유 (상자 옆 최소 여유): 매 스캔, 차 외곽 사각형(뒷축 기준 앞 --car-front / 뒤 --car-rear / 폭 --car-width)과
    ±--fov 안 유효 점 사이 최소 거리. 왼쪽(y>0) / 오른쪽 따로. --moving 이면 움직이는 동안(/odom 속도 > 0.05 또는
    /drive 속도 > 0)만. 외곽 안쪽 점(= 차체 점) 수도 셈
  - 앞 장애물 거리: 차 진행 폭(|y| ≤ --lane) 안에서 가장 가까운 점의 LiDAR 기준 x [m] (상자 인식 거리 비교용, 시뮬 gap_threshold 와 같은 기준)
  - 목표 각도: /gap/target(Marker 화살표 끝점) → atan2(y, x) [deg]. 비켜남 = 처음 1초 중앙값에서 --shift 도 이상 벗어난 첫 시각,
    그때의 앞 장애물 거리 = "상자 인식 거리"
  - 통로 중앙 오프셋: 차 옆(뒷축 + --car-front/2 기준 ±0.3 m) 왼쪽·오른쪽 벽까지 거리 → (오른쪽 − 왼쪽)/2.
    + 면 왼쪽으로 치우침 (커브 출구 쏠림, 원인 1)
  - 점 누락 패턴: 유효 비율, 구멍 길이 분포 (scan_holes.py 와 같은 계산), max_fill_gap(5) 이 덮는 누락 점 비율
"""

import argparse
import csv
import glob
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scan_holes import BINS, hole_lengths  # noqa: E402


def read_bag(path, topics):
    """{topic: [(t_sec, msg), ...]} — 없는 토픽은 빈 리스트."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    storage = 'mcap' if any(f.endswith('.mcap') for f in os.listdir(path)) else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    want = [t for t in topics if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    out = {t: [] for t in topics}
    while reader.has_next():
        topic, data, t = reader.read_next()
        out[topic].append((t * 1e-9, deserialize_message(data, cls[topic])))
    return out


def rect_distance(x, y, front, rear, half_w):
    """점 (x, y)[뒷축 기준] → 차 외곽 사각형까지 거리. 안쪽이면 0."""
    dx = np.maximum(np.maximum(-rear - x, x - front), 0.0)
    dy = np.maximum(np.abs(y) - half_w, 0.0)
    return np.hypot(dx, dy)


def scan_metrics(m, a):
    r = np.asarray(m.ranges, float)
    ang = m.angle_min + m.angle_increment * np.arange(r.size)
    with np.errstate(invalid='ignore'):
        ok = np.isfinite(r) & (r >= max(m.range_min, a.min_valid)) & (r <= m.range_max)
    roi = np.abs(ang) <= math.radians(a.fov)
    v = ok & roi
    xl, yl = r * np.cos(ang), r * np.sin(ang)           # LiDAR 기준
    xb, yb = xl + a.laser_x, yl                          # 뒷축 기준
    d = rect_distance(xb[v], yb[v], a.car_front, a.car_rear, a.car_width / 2)
    body = int((d <= 0.0).sum())
    dv, yv = d[d > 0], yb[v][d > 0]
    left = float(dv[yv > 0].min()) if (yv > 0).any() else np.inf
    right = float(dv[yv < 0].min()) if (yv < 0).any() else np.inf
    lane = v & (np.abs(yl) <= a.lane) & (xl > 0.05)
    front = float(xl[lane].min()) if lane.any() else np.inf
    xc = a.car_front / 2                                  # 차 옆 기준 x (뒷축 기준)
    side = v & (np.abs(xb - xc) <= 0.3)
    wl = float(yb[side & (yb > 0)].min()) if (side & (yb > 0)).any() else np.nan
    wr = float(-yb[side & (yb < 0)].max()) if (side & (yb < 0)).any() else np.nan
    bad = ~ok[roi]
    return dict(clear=min(left, right), clear_left=left, clear_right=right, body_pts=body,
                front=front, wall_left=wl, wall_right=wr, offset=(wr - wl) / 2,
                valid=float(ok[roi].mean()), holes=hole_lengths(bad), n_bad=int(bad.sum()), n_roi=int(roi.sum()))


def nearest(ts, series_t, series_v):
    """ts 각 시각에 가장 가까운(이전) 값."""
    if not series_t:
        return np.full(len(ts), np.nan)
    st = np.asarray(series_t)
    idx = np.clip(np.searchsorted(st, ts, side='right') - 1, 0, len(st) - 1)
    out = np.asarray(series_v, float)[idx]
    out[np.asarray(ts) < st[0]] = np.nan
    return out


def analyze(path, a):
    topics = ['/scan', '/gap/target', '/odom', '/drive', '/drive_auto']
    b = read_bag(path, topics)
    if not b['/scan']:
        raise SystemExit(f'{path}: /scan 없음')
    t0 = b['/scan'][0][0]
    rows = []
    holes, n_bad, n_roi = [], 0, 0
    for t, m in b['/scan']:
        q = scan_metrics(m, a)
        holes.append(q.pop('holes'))
        n_bad += q.pop('n_bad')
        n_roi += q.pop('n_roi')
        rows.append(dict(t=t - t0, **q))
    ts = np.array([r['t'] for r in rows]) + t0
    # 목표 각도
    tt = [t for t, m in b['/gap/target'] if len(m.points) >= 2]
    tv = [math.degrees(math.atan2(m.points[1].y, m.points[1].x)) for _, m in b['/gap/target'] if len(m.points) >= 2]
    alpha = nearest(ts, tt, tv)
    # 속도: /odom 우선, 없으면 /drive(_auto) 명령
    if b['/odom']:
        sp = nearest(ts, [t for t, _ in b['/odom']], [m.twist.twist.linear.x for _, m in b['/odom']])
        moving = np.abs(sp) > 0.05
    else:
        src = b['/drive'] or b['/drive_auto']
        sp = nearest(ts, [t for t, _ in src], [m.drive.speed for _, m in src])
        moving = np.nan_to_num(sp) > 0.0
    for r, al, s_, mv in zip(rows, alpha, sp, moving):
        r.update(alpha=al, speed=s_, moving=int(bool(mv)))

    use = [r for r in rows if r['moving']] if a.moving else rows
    if not use:
        use = rows
    i_min = int(np.argmin([r['clear'] for r in use]))
    fr = np.array([r['front'] for r in rows])
    al = np.array([r['alpha'] for r in rows])
    # 비켜남 감지
    shift_t, shift_front, alpha_ref = '', '', np.nan
    fin = np.isfinite(al)
    if fin.any():
        t_rel = np.array([r['t'] for r in rows])
        first = fin & (t_rel <= t_rel[fin][0] + 1.0)
        alpha_ref = float(np.median(al[first]))
        k = np.flatnonzero(fin & (np.abs(al - alpha_ref) >= a.shift))
        if k.size:
            shift_t, shift_front = round(float(t_rel[k[0]]), 2), round(float(fr[k[0]]), 3)
    L = np.concatenate(holes) if holes else np.zeros(0, int)
    covered = float(L[L <= a.max_fill_gap].sum() / max(n_bad, 1))
    hist = {f'holes_{lo}-{hi}' if lo != hi else f'holes_{lo}': int(((L >= lo) & (L <= hi)).sum())
            for lo, hi in BINS}
    off = np.array([r['offset'] for r in rows])
    s = dict(bag=os.path.basename(os.path.normpath(path)), scans=len(rows),
             duration=round(rows[-1]['t'], 1), moving_scans=int(sum(r['moving'] for r in rows)),
             min_clear=round(use[i_min]['clear'], 3), min_clear_t=round(use[i_min]['t'], 2),
             min_clear_side='left' if use[i_min]['clear_left'] <= use[i_min]['clear_right'] else 'right',
             min_clear_left=round(min(r['clear_left'] for r in use), 3),
             min_clear_right=round(min(r['clear_right'] for r in use), 3),
             body_pts_max=max(r['body_pts'] for r in rows),
             front_median=round(float(np.median(fr[np.isfinite(fr)])), 3) if np.isfinite(fr).any() else '',
             alpha_median=round(float(np.nanmedian(al)), 2) if fin.any() else '',
             alpha_ref=round(alpha_ref, 2) if fin.any() else '',
             shift_t=shift_t, shift_front=shift_front,
             offset_min=round(float(np.nanmin(off)), 3) if np.isfinite(off).any() else '',
             offset_max=round(float(np.nanmax(off)), 3) if np.isfinite(off).any() else '',
             valid_ratio=round(1 - n_bad / max(n_roi, 1), 3),
             hole_mean=round(float(L.mean()), 2) if L.size else 0.0, hole_max=int(L.max()) if L.size else 0,
             fill_covered=round(covered, 3), **hist)
    return s, rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+', help='bag 디렉터리 (glob 가능)')
    ap.add_argument('--out', default=None, help='timeline·summary csv 폴더')
    ap.add_argument('--car-front', type=float, default=0.446, help='[m] 뒷축→앞 범퍼 (params.yaml vehicle)')
    ap.add_argument('--car-rear', type=float, default=0.122, help='[m] 뒷축→뒤 범퍼')
    ap.add_argument('--car-width', type=float, default=0.31)
    ap.add_argument('--laser-x', type=float, default=0.29, help='[m] 뒷축→LiDAR')
    ap.add_argument('--fov', type=float, default=135.0, help='±[deg] 이 안의 점만 (scan_half_fov_deg)')
    ap.add_argument('--min-valid', type=float, default=0.15)
    ap.add_argument('--lane', type=float, default=0.20, help='[m] 앞 장애물: 진행 폭 |y| ≤ 이 값 (LiDAR 기준)')
    ap.add_argument('--shift', type=float, default=3.0, help='[deg] 목표 각도가 이만큼 바뀌면 "비켜남"')
    ap.add_argument('--moving', action='store_true', help='최소 여유를 움직이는 동안만')
    ap.add_argument('--max-fill-gap', type=int, default=5)
    a = ap.parse_args()

    paths = sorted({p for g in a.bags for p in (glob.glob(os.path.expanduser(g)) or [g]) if os.path.isdir(p)})
    if not paths:
        raise SystemExit('bag 디렉터리 없음')
    summ = []
    for p in paths:
        s, rows = analyze(p, a)
        summ.append(s)
        print(f"{s['bag']:24s} {s['duration']:5.1f}s 스캔 {s['scans']:4d}(움직임 {s['moving_scans']}) | "
              f"최소 여유 {s['min_clear']:.3f} m ({s['min_clear_side']}, t={s['min_clear_t']}s) 좌 {s['min_clear_left']} 우 {s['min_clear_right']} "
              f"차체점 {s['body_pts_max']} | 앞 장애물 {s['front_median']} m 목표 {s['alpha_median']}° "
              f"비켜남 t={s['shift_t']} @앞 {s['shift_front']} m | 오프셋 {s['offset_min']}~{s['offset_max']} m | "
              f"유효 {s['valid_ratio']:.2f} 구멍 평균 {s['hole_mean']} 최대 {s['hole_max']} 보간 {s['fill_covered']:.0%}")
        if a.out:
            os.makedirs(a.out, exist_ok=True)
            with open(os.path.join(a.out, f"{s['bag']}_timeline.csv"), 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
    if a.out:
        with open(os.path.join(a.out, 'summary.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(summ[0].keys()))
            w.writeheader()
            w.writerows(summ)
        print('→', os.path.join(a.out, 'summary.csv'))


if __name__ == '__main__':
    main()
