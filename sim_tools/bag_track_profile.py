#!/usr/bin/env python3
"""실차 bag 의 /scan 만으로 덕트 통로 모양(중심선 + 좌우 벽 거리)을 뽑아 시뮬 맵 재료로 저장.

  source /opt/ros/humble/setup.bash
  python3 sim_tools/bag_track_profile.py ~/bags/car_1203/notch_v06_run2 --t1 21.0 --end-heading 180 --extend-start 1.5 --extend-end 3.8 --trim 0.3 0.6 \
      --out sim_tools/data/car1203_notch.csv --fig docs/figures/car1203_notch_profile.png

  1 위치: /odom 은 12/3 bag 에서 속도 부호가 반대(전진인데 -0.6 m/s)·yaw 도 반대라 쓰지 않음.
    스캔끼리 ICP(점→점, 키프레임 0.15 m / 0.1 rad 마다 갱신)로 LiDAR 위치를 구함. 처음 스캔 = 원점, +x = 처음 정면
  2 [t0, t1] 스캔을 그 위치로 쌓음 (±150°, 0.15~3 m)
  3 기준선 = LiDAR 궤적(+ 앞뒤 직선 연장) 가우시안 평활 → 벽 점을 기준선에 투영해 2 cm 마다 좌/우 벽 거리
    (거리 30 백분위수 = 벽 띠의 차 쪽 면). 좌우 거리 차의 절반만큼 기준선을 옮겨 다시 계산 (2회) → 통로 중심선
  4 csv: s, x, y, w_left, w_right [m]. 벽 점이 없던 곳(코너 안쪽 등)은 앞뒤 값 선형 보간, nan_* 열 = 보간 여부
축: 진행 방향 기준 왼쪽 = left (반시계 트랙의 안쪽), 오른쪽 = right (바깥).
정확도: ICP 누적 오차로 벽 띠 두께 약 5~10 cm. 같은 코너를 notch_v05_run1 로 뽑아 비교 (docs/session_log.md 12/3).
"""

import argparse
import os
import sys

import numpy as np
from scipy.ndimage import gaussian_filter1d, median_filter
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_car_bag import read_bag  # noqa: E402

DS = 0.02


def scan_points(r, ang, rmin=0.2, rmax=8.0, fov=150.0):
    ok = np.isfinite(r) & (r > rmin) & (r < rmax) & (np.abs(ang) < np.deg2rad(fov))
    return np.c_[r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])]


def icp(src, dst_tree, dst, T0, iters=30):
    """src 를 dst 에 맞추는 2D 강체 변환 (x, y, th)."""
    T = T0.copy()
    for k in range(iters):
        c, s = np.cos(T[2]), np.sin(T[2])
        p = src @ np.array([[c, s], [-s, c]]) + T[:2]
        dd, j = dst_tree.query(p)
        m = dd < max(0.3 * 0.7 ** k, 0.05)
        if m.sum() < 30:
            break
        a, b = src[m], dst[j[m]]
        ma, mb = a.mean(0), b.mean(0)
        U, _, Vt = np.linalg.svd((a - ma).T @ (b - mb))
        Rm = Vt.T @ U.T
        if np.linalg.det(Rm) < 0:
            Vt[1] *= -1
            Rm = Vt.T @ U.T
        t = mb - Rm @ ma
        T = np.array([t[0], t[1], np.arctan2(Rm[1, 0], Rm[0, 0])])
    return T


def scan_poses(ranges, ang):
    """스캔마다 LiDAR 위치 (x, y, th) — 키프레임 ICP."""
    key = scan_points(ranges[0], ang)
    tree = cKDTree(key)
    kpose, rel = np.zeros(3), np.zeros(3)
    poses = [np.zeros(3)]
    for r in ranges[1:]:
        p = scan_points(r, ang)
        T = icp(p, tree, key, rel)
        rel = T
        c, s = np.cos(kpose[2]), np.sin(kpose[2])
        poses.append(np.array([kpose[0] + c * T[0] - s * T[1], kpose[1] + s * T[0] + c * T[1],
                               kpose[2] + T[2]]))
        if np.hypot(*T[:2]) > 0.15 or abs(T[2]) > 0.1:
            key, tree, kpose, rel = p, cKDTree(p), poses[-1], np.zeros(3)
    return np.array(poses)


def resample(c, ds=DS):
    L = np.r_[0, np.cumsum(np.hypot(*np.diff(c, axis=0).T))]
    s = np.arange(0, L[-1], ds)
    return np.c_[np.interp(s, L, c[:, 0]), np.interp(s, L, c[:, 1])]


def smooth(c, sigma):
    return np.c_[gaussian_filter1d(c[:, 0], sigma, mode='nearest'),
                 gaussian_filter1d(c[:, 1], sigma, mode='nearest')]


def wall_offsets(c, pts, max_off=1.3, pct=30):
    """중심선 c 의 점마다 좌/우 벽 거리 (점 없으면 nan). 반환 (법선(오른쪽), w_left, w_right)."""
    t = np.gradient(c, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    n = np.c_[t[:, 1], -t[:, 0]]                       # 진행 방향 오른쪽
    _, j = cKDTree(c).query(pts)
    d = pts - c[j]
    off = np.einsum('ij,ij->i', d, n[j])
    along = np.einsum('ij,ij->i', d, t[j])
    keep = np.abs(along) < 0.03
    j, off = j[keep], off[keep]
    wl = np.full(len(c), np.nan)
    wr = np.full(len(c), np.nan)
    order = np.argsort(j)
    j, off = j[order], off[order]
    bounds = np.searchsorted(j, np.arange(len(c) + 1))
    for k in range(len(c)):
        o = off[bounds[k]:bounds[k + 1]]
        r = o[(o > 0.15) & (o < max_off)]
        l = -o[(o < -0.15) & (o > -max_off)]
        if r.size >= 5:
            wr[k] = np.percentile(r, pct)
        if l.size >= 5:
            wl[k] = np.percentile(l, pct)
    return n, wl, wr


def fill(w):
    s = np.arange(w.size)
    g = np.isfinite(w)
    return np.interp(s, s[g], w[g])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--t0', type=float, default=1.0, help='[s] 첫 스캔 기준 시작 (LIDAR 모드 이후)')
    ap.add_argument('--t1', type=float, default=22.0, help='[s] 끝 (충돌·정지 전)')
    ap.add_argument('--extend-start', type=float, default=1.0, help='[m] 기준선 시작 쪽 직선 연장')
    ap.add_argument('--extend-end', type=float, default=3.0, help='[m] 기준선 끝 쪽 직선 연장')
    ap.add_argument('--end-heading', type=float, default=None,
                    help='[deg] 끝 쪽 연장 방향 (ICP 좌표). 없으면 마지막 궤적 방향 — 충돌 직전 방향이면 틀어짐')
    ap.add_argument('--smooth', type=float, default=0.6,
                    help='[m] 중심선 가우시안 σ. 코너 곡률 반지름이 안쪽 벽 거리보다 작으면 안쪽 벽이 투영 안 됨 → 키움')
    ap.add_argument('--trim', type=float, nargs=2, default=(0.5, 0.6), metavar=('START', 'END'),
                    help='[m] 결과 앞뒤에서 버릴 길이 (벽 점이 없는 연장 부분)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--fig', default=None)
    a = ap.parse_args()

    b = read_bag(os.path.expanduser(a.bag), ['/scan'])
    scans = b['/scan']
    m0 = scans[0][1]
    ang = m0.angle_min + m0.angle_increment * np.arange(len(m0.ranges))
    ts = np.array([t for t, _ in scans]) - scans[0][0]
    R = np.array([np.asarray(m.ranges, float) for _, m in scans])
    P = scan_poses(R, ang)
    print(f'스캔 {len(ts)}, ICP 끝 위치 {P[-1].round(2)}')

    sel = np.flatnonzero((ts >= a.t0) & (ts <= a.t1))
    pts = []
    for i in sel:
        x, y, th = P[i]
        q = scan_points(R[i], ang, 0.15, 3.0)
        c, s = np.cos(th), np.sin(th)
        pts.append(np.c_[x + c * q[:, 0] - s * q[:, 1], y + s * q[:, 0] + c * q[:, 1]])
    pts = np.vstack(pts)

    tr = P[sel, :2]
    step = np.r_[True, np.hypot(*np.diff(tr, axis=0).T) > 0.005]
    tr = tr[step]                                   # 정지 중 스캔(ICP 잡음) 제거
    far0 = np.flatnonzero(np.hypot(*(tr - tr[0]).T) > 0.3)
    far1 = np.flatnonzero(np.hypot(*(tr - tr[-1]).T) > 0.3)
    h0 = tr[far0[0]] - tr[0]                        # 처음 0.3 m 움직인 방향
    h1 = tr[-1] - tr[far1[-1]]
    h0, h1 = h0 / np.linalg.norm(h0), h1 / np.linalg.norm(h1)
    if a.end_heading is not None:
        h1 = np.array([np.cos(np.deg2rad(a.end_heading)), np.sin(np.deg2rad(a.end_heading))])
    ext0 = tr[0] - np.outer(np.linspace(a.extend_start, 0.05, 20), h0)
    ext1 = tr[-1] + np.outer(np.linspace(0.05, a.extend_end, 60), h1)
    c = smooth(resample(np.vstack([ext0, tr, ext1]), 0.05), 8)
    c = resample(c)
    for it in range(3):
        n, wl, wr = wall_offsets(c, pts)
        if it == 2:
            break
        shift = gaussian_filter1d((fill(wr) - fill(wl)) / 2, 15)
        c = resample(smooth(c + n * shift[:, None], a.smooth / DS))

    s = np.arange(len(c)) * DS
    k0, k1 = int(a.trim[0] / DS), len(c) - int(a.trim[1] / DS)
    c, wl, wr, s = c[k0:k1], wl[k0:k1], wr[k0:k1], s[k0:k1] - s[k0]
    nan_l, nan_r = ~np.isfinite(wl), ~np.isfinite(wr)
    wlf = median_filter(fill(wl), 5, mode='nearest')
    wrf = median_filter(fill(wr), 5, mode='nearest')
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    hdr = (f'# {os.path.basename(os.path.normpath(a.bag))} t {a.t0}-{a.t1} s, sim_tools/bag_track_profile.py\n'
           's,x,y,w_left,w_right,nan_left,nan_right')
    np.savetxt(a.out, np.c_[s, c, wlf, wrf, nan_l, nan_r], delimiter=',', header=hdr, comments='',
               fmt=['%.3f', '%.4f', '%.4f', '%.4f', '%.4f', '%d', '%d'])
    t = np.gradient(c, axis=0)
    kappa = np.gradient(np.unwrap(np.arctan2(t[:, 1], t[:, 0]))) / DS      # + = 왼쪽으로 돎
    inner = np.where(kappa > 0, wlf, wrf)                                   # 곡률 중심 쪽 벽 거리
    bad = (np.abs(kappa) * inner > 0.9).mean()
    print(f'중심선 최소 곡률 반지름 {1 / np.abs(kappa).max():.2f} m, 안쪽 벽 거리 > 0.9 R 인 비율 {bad:.1%} '
          '(0 이어야 벽을 중심선 기준 거리로 다시 그릴 수 있음)')
    print(f'→ {a.out}: 길이 {s[-1]:.2f} m, 폭 {np.min(wlf + wrf):.2f}~{np.max(wlf + wrf):.2f} m, '
          f'보간 비율 왼 {nan_l.mean():.0%} 오른 {nan_r.mean():.0%}')

    if a.fig:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        n, _, _ = wall_offsets(c, pts[:10])
        fig, ax = plt.subplots(1, 2, figsize=(17, 7.5), gridspec_kw=dict(width_ratios=[1, 1.2]))
        ax[0].scatter(pts[:, 0], pts[:, 1], s=0.1, c='0.6', label='scan points (ICP)')
        ax[0].plot(*c.T, 'b-', lw=1, label='centerline')
        ax[0].plot(*(c + n * wrf[:, None]).T, 'r-', lw=1, label='right wall (w_right)')
        ax[0].plot(*(c - n * wlf[:, None]).T, 'g-', lw=1, label='left wall (w_left)')
        for sk in range(0, int(s[-1]) + 1):
            k = min(int(sk / DS), len(c) - 1)
            ax[0].annotate(f's{sk}', c[k], color='b', fontsize=8)
        ax[0].set_aspect('equal')
        ax[0].grid(True)
        ax[0].legend(fontsize=8)
        ax[0].set_title(os.path.basename(os.path.normpath(a.bag)))
        ax[1].plot(s, wrf, 'r-', label='w_right (outer)')
        ax[1].plot(s, wlf, 'g-', label='w_left (inner)')
        ax[1].plot(s, wlf + wrf, 'k-', label='width')
        ax[1].plot(s[nan_r], wrf[nan_r], 'r.', ms=2)
        ax[1].plot(s[nan_l], wlf[nan_l], 'g.', ms=2)
        ax[1].set_xlabel('s [m]')
        ax[1].set_ylabel('[m]')
        ax[1].grid(True)
        ax[1].legend(fontsize=8)
        ax[1].set_title('dots = interpolated (no wall points)')
        os.makedirs(os.path.dirname(os.path.abspath(a.fig)), exist_ok=True)
        fig.savefig(a.fig, dpi=80, bbox_inches='tight')
        print(f'→ {a.fig}')


if __name__ == '__main__':
    main()
