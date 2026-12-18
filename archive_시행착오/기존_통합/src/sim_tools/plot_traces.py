#!/usr/bin/env python3
"""여러 주행 궤적(eval_gap_follow.py --trace 결과)을 같은 맵 위에 겹쳐 그림.

  python3 -I sim_tools/plot_traces.py --map track_w1.0_b0.4 --out docs/traj_w1.0_b0.4.png \
      --trace baseline=sim_tools/results/baseline_track_w1.0_b0.4_0_trace.csv \
      --trace all_on=sim_tools/results/all_on_track_w1.0_b0.4_0_trace.csv

python3 -I 로 실행 (~/.local 의 matplotlib 이 numpy>=1.23 을 요구해서 시스템 numpy 1.22 와 충돌).
trace 에 lidar 열이 있으면: 점선 = 중심선 추종(카메라 대용), 실선 = gap follow, ▲ = LiDAR 전환점.
그림 글자는 영어 (한글 폰트 없는 PC/Jetson 에서도 깨지지 않게). 궤적 끝이 x 표시면 충돌, o 면 완주(카메라 구간 도착)/시간초과.
"""

import argparse
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_gap_follow import footprint_hit, load_map  # noqa: E402

COLORS = ['#d62728', '#1f77b4', '#2ca02c', '#ff7f0e', '#9467bd']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--trace', action='append', required=True, metavar='LABEL=PATH')
    ap.add_argument('--title', default=None)
    a = ap.parse_args()

    m = load_map(a.map)
    h, w = m['free'].shape
    ox, oy = m['origin']
    fig, ax = plt.subplots(figsize=(11, 6))
    ax.imshow(m['free'], cmap='gray', vmin=-0.3, vmax=1,
              extent=[ox, ox + w * m['res'], oy, oy + h * m['res']])
    tr = m['track']
    if tr is not None and tr.break_s:
        b0, b1 = tr.break_s
        xs = [tr.to_world(s)[:2] for s in np.linspace(b0, b1, 30)]
        ax.plot(*np.array(xs).T, color='gold', lw=6, alpha=0.4, label='camera section (no walls)')

    for i, spec in enumerate(a.trace):
        label, path = spec.split('=', 1)
        d = np.genfromtxt(path, delimiter=',', names=True)
        c = COLORS[i % len(COLORS)]
        if 'lidar' in d.dtype.names and (d['lidar'] < 0.5).any():
            # 중심선 추종(카메라 대용) 구간은 점선, LiDAR(gap follow) 구간은 실선, 전환점 ▲
            on = d['lidar'] > 0.5
            i = int(np.argmax(on)) if on.any() else len(d)
            ax.plot(d['x'][:i + 1], d['y'][:i + 1], color=c, lw=1.5, ls='--', alpha=0.7)
            ax.plot(d['x'][i:], d['y'][i:], color=c, lw=2, label=label)
            if on.any():
                ax.plot(d['x'][i], d['y'][i], '^', color=c, ms=11, mec='k')
        else:
            ax.plot(d['x'], d['y'], color=c, lw=2, label=label)
        crashed = footprint_hit(m, d['x'][-1], d['y'][-1], d['yaw'][-1]) or \
            footprint_hit(m, d['x'][-1] + 0.02 * np.cos(d['yaw'][-1]),
                          d['y'][-1] + 0.02 * np.sin(d['yaw'][-1]), d['yaw'][-1])
        ax.plot(d['x'][-1], d['y'][-1], 'x' if crashed else 'o', color=c, ms=14, mew=3)

    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    title = a.title or os.path.splitext(os.path.basename(a.out))[0]
    if tr is not None and tr.gap_minus_car is not None:
        title += f'   (box gap - car width = {tr.gap_minus_car:+.2f} m)'
    ax.set_title(title)
    ax.legend(loc='upper right', fontsize=9)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fig.savefig(a.out, dpi=90, bbox_inches='tight')
    print(a.out)


if __name__ == '__main__':
    main()
