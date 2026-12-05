#!/usr/bin/env python3
"""대회 트랙 근사 맵 생성 → team1_bringup/maps/track_w{폭}_b{막는비율}.{png,yaml} + _meta.yaml

  python3 sim_tools/make_track_maps.py --preview       # 기본 5종 (아래 DEFAULT)
  python3 sim_tools/make_track_maps.py --combos 0.9:0.4 --res 0.02
  python3 sim_tools/make_track_maps.py --measured sim_tools/data/car1203_notch.csv --name track_c1203 \
      --marks box:9.3 corner:12.3 --preview     # 12/3 실차 bag 통로(LiDAR 구간) + 합성 U턴(카메라 구간)

block(막는 비율) = 상자 깊이 / 통로 폭. 0.4 = 기본 시험, 0.5 = 한계 시험.

f1tenth_gym 맵 형식: 흰색(255)=free, 검정(0)=벽, yaml 의 origin = 이미지 왼쪽 아래 모서리.
"""

import argparse
import os
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from track import CAR_WIDTH, default_track, lidar_start_s, measured_track  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(REPO, 'team1_bringup', 'maps')
# (폭, 막는 비율): 폭 1.0 에서 비율 3종 + 비율 0.4 에서 폭 2종
DEFAULT = [(1.0, 0.3), (1.0, 0.4), (1.0, 0.5), (0.8, 0.4), (1.2, 0.4)]


def write_map(track, name, res, out_dir, start_s=None):
    if start_s is None:
        start_s = track.break_range[0] + 1.0      # 카메라 구간 시작 + 1 m
    occ, ox, oy = track.occupancy(res)
    img = np.where(occ, 0, 255).astype(np.uint8)
    Image.fromarray(img).save(os.path.join(out_dir, name + '.png'), optimize=True)
    with open(os.path.join(out_dir, name + '.yaml'), 'w') as f:
        f.write(f'image: {name}.png\nresolution: {res:.6f}\n'
                f'origin: [{ox:.6f}, {oy:.6f}, 0.000000]\nnegate: 0\n'
                f'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    sx, sy, syaw = track.to_world(start_s, 0.0)
    ls = lidar_start_s(track)
    lx, ly, lyaw = track.to_world(ls, 0.0)
    b0, b1 = track.break_range
    blk = track.boxes[0].block if track.boxes else 0.0
    gap = track.width * (1 - blk)
    with open(os.path.join(out_dir, name + '_meta.yaml'), 'w') as f:
        f.write('# sim_tools/track.py 로 생성. 평가 스크립트가 읽음\n')
        f.write(f'width: {track.width}\nL: {track.L}\nR: {track.R}\n'
                f'wall_t: {track.wall_t}\nbreak_frac: {track.break_frac}\n'
                f'room_margin: {track.room_margin}\nperimeter: {track.perimeter:.4f}\n'
                f'break_s: [{b0:.3f}, {b1:.3f}]\n')
        f.write(f'block: {blk}\nbox_gap: {gap:.3f}            # 상자 옆 남는 틈 [m]\n'
                f'gap_minus_car: {gap - CAR_WIDTH:.3f}      # 틈 - 차폭({CAR_WIDTH}, 임시값)\n')
        f.write(f'start: {{s: {start_s:.3f}, x: {sx:.4f}, y: {sy:.4f}, yaw: {syaw:.4f}}}'
                f'   # 카메라 구간 안 (미션 평가 출발점)\n')
        f.write(f'lidar_start: {{s: {ls:.3f}, x: {lx:.4f}, y: {ly:.4f}, yaw: {lyaw:.4f}}}'
                f'   # 카메라 구간 끝 (ROS·rviz 로 LiDAR 구간만 볼 때 출발점)\n')
        f.write('boxes:\n')
        for b in track.boxes:
            f.write(f'  - {{s: {b.s:.3f}, side: {b.side}, length: {b.length}, block: {b.block}}}\n')
    return img, (ox, oy)


def write_poly_map(track, name, res, out_dir, source=''):
    """PolyTrack → png/yaml + _geom.csv(중심선·벽 거리) + _meta.yaml(kind: poly)."""
    occ, ox, oy = track.occupancy(res)
    img = np.where(occ, 0, 255).astype(np.uint8)
    Image.fromarray(img).save(os.path.join(out_dir, name + '.png'), optimize=True)
    with open(os.path.join(out_dir, name + '.yaml'), 'w') as f:
        f.write(f'image: {name}.png\nresolution: {res:.6f}\n'
                f'origin: [{ox:.6f}, {oy:.6f}, 0.000000]\nnegate: 0\n'
                f'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    track.save_geometry(os.path.join(out_dir, name + '_geom.csv'))
    b0, b1 = track.break_range
    start_s = b0 + 1.0
    sx, sy, syaw = track.to_world(start_s, 0.0)
    ls = lidar_start_s(track)
    lx, ly, lyaw = track.to_world(ls, 0.0)
    with open(os.path.join(out_dir, name + '_meta.yaml'), 'w') as f:
        f.write(f'# sim_tools/make_track_maps.py --measured {source}. 평가 스크립트가 읽음\n')
        f.write(f'kind: poly\ngeometry: {name}_geom.csv   # s,x,y,w_left,w_right,walled\n')
        f.write(f'width: {track.width}            # 합성(카메라) 구간 폭\nwall_t: {track.wall_t}\n'
                f'room_margin: {track.room_margin}\nperimeter: {track.perimeter:.4f}\n'
                f'break_s: [{b0:.3f}, {b1:.3f}]\n')
        f.write(f'start: {{s: {start_s:.3f}, x: {sx:.4f}, y: {sy:.4f}, yaw: {syaw:.4f}}}\n')
        f.write(f'lidar_start: {{s: {ls:.3f}, x: {lx:.4f}, y: {ly:.4f}, yaw: {lyaw:.4f}}}\n')
        f.write('boxes: []\nmarks:            # 평가 box{j}_clear = 이 s ±BOX_WINDOW 구간 최소 여유\n')
        for nm, ms in track.marks:
            f.write(f'  - {{name: {nm}, s: {ms:.3f}}}\n')
    return img, (ox, oy)


def preview_poly(track, img, ox, oy, res, name):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    h, wpx = img.shape
    fig, ax = plt.subplots(figsize=(9, 9))
    ax.imshow(img, cmap='gray', extent=[ox, ox + wpx * res, oy, oy + h * res])
    b0, b1 = track.break_range
    cam = np.array([track.to_world(v)[:2] for v in np.linspace(b0, b1, 60)])
    ax.plot(cam[:, 0], cam[:, 1], color='gold', lw=6, alpha=0.5, label='camera section (no walls)')
    sx, sy, yaw = track.to_world(b0 + 1.0)
    ax.arrow(sx, sy, 0.6 * np.cos(yaw), 0.6 * np.sin(yaw), width=0.06, color='r')
    for sk in range(0, int(track.perimeter) + 1):
        x, y, _ = track.to_world(sk)
        ax.plot(x, y, 'b.', ms=3)
        ax.annotate(f'{sk}', (x, y), color='b', fontsize=7)
    for nm, ms in track.marks:
        x, y, _ = track.to_world(ms)
        ax.plot(x, y, 'mo', ms=6)
        ax.annotate(nm, (x, y), color='m', xytext=(5, 5), textcoords='offset points')
    ax.legend(loc='lower left', fontsize=8)
    ax.set_title(f'{name}  (blue = s [m], red arrow = start, CCW)')
    os.makedirs(os.path.join(REPO, 'docs', 'figures'), exist_ok=True)
    fig.savefig(os.path.join(REPO, 'docs', 'figures', f'{name}_preview.png'), dpi=80, bbox_inches='tight')
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--combos', nargs='+', default=[f'{w}:{b}' for w, b in DEFAULT],
                    metavar='폭:비율')
    ap.add_argument('--res', type=float, default=0.02)
    ap.add_argument('--out', default=OUT)
    ap.add_argument('--preview', action='store_true', help='docs 용 미리보기 png 저장')
    ap.add_argument('--measured', default=None, metavar='CSV',
                    help='bag_track_profile.py 프로파일 → 실측 통로 + 합성 U턴 맵 (--combos 무시)')
    ap.add_argument('--name', default=None, help='--measured 맵 이름')
    ap.add_argument('--marks', nargs='*', default=[], metavar='이름:s',
                    help='--measured: 최소 여유를 따로 볼 위치 (프로파일 s, 실측 시작 = 0)')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    if a.measured:
        marks = [(m.split(':')[0], float(m.split(':')[1])) for m in a.marks]
        t = measured_track(a.measured, marks=marks)
        name = a.name or 'track_' + os.path.splitext(os.path.basename(a.measured))[0]
        img, (ox, oy) = write_poly_map(t, name, a.res, a.out, os.path.relpath(a.measured, REPO))
        b0, b1 = t.break_range
        print(f'{name}: {img.shape[1]}x{img.shape[0]} px, 둘레 {t.perimeter:.2f} m, '
              f'카메라 구간 s {b0:.2f}~{b1:.2f}, 실측 폭 {np.min(t.w_left + t.w_right):.2f}~'
              f'{np.max(t.w_left + t.w_right):.2f} m')
        if a.preview:
            preview_poly(t, img, ox, oy, a.res, name)
        return
    for c in a.combos:
        w, b = (float(v) for v in c.split(':'))
        t = default_track(w, b)
        name = f'track_w{w:.1f}_b{b:.1f}'
        img, (ox, oy) = write_map(t, name, a.res, a.out)
        gap = w * (1 - b)
        print(f'{name}: {img.shape[1]}x{img.shape[0]} px, 둘레 {t.perimeter:.2f} m, '
              f'틈 {gap:.2f} m, 틈-차폭 {gap - CAR_WIDTH:+.2f} m')
        if a.preview:
            os.makedirs(os.path.join(REPO, 'docs', 'figures'), exist_ok=True)
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            h, wpx = img.shape
            fig, ax = plt.subplots(figsize=(10, 5))
            ax.imshow(img, cmap='gray', extent=[ox, ox + wpx * a.res, oy, oy + h * a.res])
            sx, sy, yaw = t.to_world(t.break_range[0] + 1.0)
            ax.arrow(sx, sy, 0.6 * np.cos(yaw), 0.6 * np.sin(yaw), width=0.06, color='r')
            b0, b1 = t.break_range
            cam = np.array([t.to_world(v)[:2] for v in np.linspace(b0, b1, 40)])
            ax.plot(cam[:, 0], cam[:, 1], color='gold', lw=6, alpha=0.5)
            ax.set_title(f'{name}  gap-car={gap - CAR_WIDTH:+.2f} m  (red arrow = start in camera section, CCW)')
            fig.savefig(os.path.join(REPO, 'docs', 'figures', f'{name}_preview.png'), dpi=80,
                        bbox_inches='tight')
            plt.close(fig)


if __name__ == '__main__':
    main()
