#!/usr/bin/env python3
"""수업 원본(sim_baseline) vs 지금(gap_safe) 나란히 비교 영상 (Proposal 발표용).

  # 1) 주행 기록 (시스템 python3, venv 끔 — f110_gym 이 ~/.local)
  python3 sim_tools/make_compare_video.py record
  # 2) 영상 그리기 (matplotlib 때문에 python3 -I)
  python3 -I sim_tools/make_compare_video.py render

장면 (맵 track_w1.0_b0.4, eval_gap_follow.run_once 그대로 = 평가와 같은 주행, seed 0):
  A 미션 출발(카메라 구간 s≈4) — 카메라→LiDAR 전환 후 커브·상자 구간. 원본이 실패하면 그 장면 포함
  B 상자 구간 직전(s 12.5, LiDAR 통로)에서 출발 — 둘 다 상자 3개를 만나게 해서 상자 처리만 비교
화면: 위에서 본 맵(차 따라가는 창) + 지나온 궤적 + LiDAR 점 + 목표점(별, 선) + 설정 이름·속도·모드, 오른쪽 위 전체 맵.
결과: sim_tools/results/video/compare_baseline_vs_safe.mp4 (기록 pkl 도 같은 폴더)
"""

import argparse
import os
import pickle
import subprocess
import sys
from types import SimpleNamespace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
OUT = os.path.join(HERE, 'results', 'video')
CFG = os.path.join(REPO, 'team1_bringup', 'config')
MAP = 'track_w1.0_b0.4'

RUNS = {   # 이름: (설정 파일, 화면 표시 이름)
    'baseline': ('sim_baseline.yaml', '수업 원본  (sim_baseline.yaml, 최고 1.5 m/s)'),
    'safe': ('gap_safe.yaml', '우리 방식  (gap_safe.yaml, lookahead 1.5, 최고 1.0 m/s)'),
}
SCENES = {  # 이름: (출발 s 또는 None=맵 start, 최대 시뮬 시간 [s])
    'A': (None, 40.0),
    'B': (12.5, 16.0),
}


# ───────────────────────── record ─────────────────────────

def record(a):
    import gym  # noqa: F401  (f110_gym 등록)
    import eval_gap_follow as ev

    mm, lf = ev.load_mode_manager_params()
    m = ev.load_map(MAP)
    os.makedirs(OUT, exist_ok=True)
    data = {}
    for scene, (start_s, tmax) in SCENES.items():
        for name, (yml, _) in RUNS.items():
            cfg = ev.load_config(os.path.join(CFG, yml))
            env = gym.make('f110_gym:f110-v0', map=m['base'], map_ext='.png', num_agents=1,
                           timestep=0.01, lidar_dist=ev.LIDAR_DIST)
            for ag in env.sim.agents:
                ag.ttc_thresh = -1e9
            args = SimpleNamespace(rate=20.0, delay=0.0, range_noise=0.0, dropout=0.0,
                                   dropout_mode='random', dropout_burst=5.0, mm=mm,
                                   follow_lookahead=float(lf['lookahead']), wheelbase=float(lf['wheelbase']),
                                   follow_speed=1.0, section_only=False, laps=1, timeout=tmax,
                                   transition_len=3.0, trace=False, start_s=start_s, out=OUT, tag='video',
                                   _map=MAP)
            rec = []
            row = ev.run_once(env, m, cfg, a.seed, args, record=rec)
            env.close()
            data[(scene, name)] = dict(rec=rec, row=row)
            print(f"{scene} {name}: {row['result']} t={row['sim_time']} col_s={row['col_s']} "
                  f"box={row['box1_clear']}/{row['box2_clear']}/{row['box3_clear']}", flush=True)
    data['meta'] = dict(car_front=ev.CAR_FRONT, car_rear=ev.CAR_REAR, car_w=ev.CAR_W,
                        lidar_dist=ev.LIDAR_DIST, scan_fov=ev.SCAN_FOV, scan_n=ev.SCAN_N, seed=a.seed)
    path = os.path.join(OUT, 'compare_record.pkl')
    with open(path, 'wb') as f:
        pickle.dump(data, f)
    print('→', path)


# ───────────────────────── render ─────────────────────────

RESULT_KO = {'collision': '충돌', 'off_track': '트랙 이탈', 'finish': '완주', 'timeout': '진행 중',
             'stall': '정지', 'reverse': '역주행'}


def render(a):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.patches import Polygon
    import eval_gap_follow as ev

    for f in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
              '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'):
        if os.path.exists(f):
            font_manager.fontManager.addfont(f)
    plt.rcParams['font.family'] = 'Noto Sans CJK JP'
    plt.rcParams['axes.unicode_minus'] = False

    with open(os.path.join(OUT, 'compare_record.pkl'), 'rb') as f:
        data = pickle.load(f)
    meta = data['meta']
    m = ev.load_map(MAP)
    tr = m['track']
    h, w = m['free'].shape
    ox, oy = m['origin']
    extent = [ox, ox + w * m['res'], oy, oy + h * m['res']]
    ang = -meta['scan_fov'] / 2 + meta['scan_fov'] / (meta['scan_n'] - 1) * np.arange(meta['scan_n'])

    def box_poly(b):
        hw = tr.width / 2
        d = tr.width * b.block
        o0, o1 = (hw - d, hw) if b.side == 'outer' else (-hw, -hw + d)
        ss = np.linspace(b.s - b.length / 2, b.s + b.length / 2, 6)
        pts = [tr.to_world(s, o0)[:2] for s in ss] + [tr.to_world(s, o1)[:2] for s in ss[::-1]]
        return np.array(pts)
    boxes = [box_poly(b) for b in tr.boxes]
    cam = np.array([tr.to_world(s)[:2] for s in np.linspace(*tr.break_s, 40)])
    centre = np.array([tr.to_world(s)[:2] for s in np.linspace(0, tr.perimeter, 300)])

    W, H, DPI = 1920, 1080, 100
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor='#111418')
    ttl = fig.text(0.5, 0.955, '', ha='center', va='center', color='white', fontsize=26, weight='bold')
    sub = fig.text(0.5, 0.905, '', ha='center', va='center', color='#c8ccd2', fontsize=17)
    foot = fig.text(0.5, 0.03, '', ha='center', va='center', color='#8a9099', fontsize=13)
    COL = {'baseline': '#ff6b5b', 'safe': '#4fb3ff'}
    VIEW_W, VIEW_H = 5.2, 4.4

    panels = {}
    for i, name in enumerate(RUNS):
        ax = fig.add_axes([0.02 + i * 0.49, 0.07, 0.47, 0.79])
        ax.set_facecolor('#111418')
        ax.imshow(~m['free'], cmap='gray_r', vmin=-0.2, vmax=1.6, extent=extent, interpolation='nearest')
        ax.plot(*cam.T, color='gold', lw=14, alpha=0.18, solid_capstyle='butt')
        for bp in boxes:
            ax.add_patch(Polygon(bp, closed=True, fc='#ff9f1c', ec='#ffd08a', lw=1.5, zorder=3))
        ax.set_xticks([]), ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_color(COL[name]), sp.set_linewidth(3)
        traj, = ax.plot([], [], color=COL[name], lw=2.5, alpha=0.9, zorder=4)
        scan = ax.scatter([], [], s=7, c='#7CFC9A', alpha=0.85, zorder=5, lw=0)
        car = Polygon(np.zeros((4, 2)), closed=True, fc=COL[name], ec='white', lw=1.5, zorder=7)
        ax.add_patch(car)
        tline, = ax.plot([], [], color='#ff3df5', lw=2, ls='--', zorder=6)
        tstar, = ax.plot([], [], marker='*', ms=24, color='#ff3df5', mec='white', mew=1.2, zorder=8)
        name_t = ax.text(0.02, 0.975, RUNS[name][1], transform=ax.transAxes, va='top', color='white',
                         fontsize=16, weight='bold', bbox=dict(fc=COL[name], ec='none', alpha=0.85, pad=5))
        info_t = ax.text(0.02, 0.895, '', transform=ax.transAxes, va='top', color='white', fontsize=17,
                         family='Noto Sans CJK JP', bbox=dict(fc='black', ec='none', alpha=0.6, pad=5))
        banner = ax.text(0.34, 0.12, '', transform=ax.transAxes, ha='center', va='center', color='white',
                         fontsize=28, weight='bold', zorder=20,
                         bbox=dict(fc='#c0392b', ec='white', lw=2, alpha=0.9, pad=12))
        banner.set_visible(False)
        # 전체 맵 (오른쪽 아래)
        mini = ax.inset_axes([0.69, 0.02, 0.30, 0.25])
        mini.imshow(~m['free'], cmap='gray_r', vmin=-0.2, vmax=1.6, extent=extent)
        mini.plot(*cam.T, color='gold', lw=4, alpha=0.4)
        for bp in boxes:
            mini.add_patch(Polygon(bp, closed=True, fc='#ff9f1c', ec='none'))
        mini.set_xlim(extent[0] + 1.2, extent[1] - 1.2), mini.set_ylim(extent[2] + 1.2, extent[3] - 1.2)
        mini.set_xticks([]), mini.set_yticks([])
        mini.set_facecolor('#111418')
        mtraj, = mini.plot([], [], color=COL[name], lw=1.5)
        mdot, = mini.plot([], [], 'o', color=COL[name], mec='white', ms=7)
        panels[name] = dict(ax=ax, traj=traj, scan=scan, car=car, tline=tline, tstar=tstar, info=info_t,
                            banner=banner, mtraj=mtraj, mdot=mdot)

    F, R, CW, LD = meta['car_front'], meta['car_rear'], meta['car_w'], meta['lidar_dist']
    body = np.array([[F, CW / 2], [F, -CW / 2], [-R, -CW / 2], [-R, CW / 2]])

    def draw(name, rec, row, t, ended_banner):
        p = panels[name]
        times = np.array([r['t'] for r in rec])
        j = int(np.clip(np.searchsorted(times, t, side='right') - 1, 0, len(rec) - 1))
        r = rec[j]
        x, y, yaw = r['x'], r['y'], r['yaw']
        done = t > times[-1] + 0.05
        if done and row['result'] in ('collision', 'off_track') and row['col_x'] != '':
            x, y = row['col_x'], row['col_y']
        c, s = np.cos(yaw), np.sin(yaw)
        Rm = np.array([[c, -s], [s, c]])
        p['car'].set_xy(body @ Rm.T + [x, y])
        xs = np.array([q['x'] for q in rec[:j + 1]] + [x])
        ys = np.array([q['y'] for q in rec[:j + 1]] + [y])
        p['traj'].set_data(xs, ys)
        p['mtraj'].set_data(xs, ys)
        p['mdot'].set_data([x], [y])
        lx, ly = x + LD * c, y + LD * s
        sc = r['scan'].astype(float)
        ok = (sc > 0.05) & (sc < 9.5)
        pts = np.c_[lx + sc[ok] * np.cos(yaw + ang[ok]), ly + sc[ok] * np.sin(yaw + ang[ok])]
        p['scan'].set_offsets(pts if len(pts) else np.zeros((0, 2)))
        if r['alpha'] is not None and not done:
            d = min(r['tdist'], 9.5)
            gx, gy = lx + d * np.cos(yaw + r['alpha']), ly + d * np.sin(yaw + r['alpha'])
            p['tline'].set_data([lx, gx], [ly, gy])
            p['tstar'].set_data([gx], [gy])
        else:
            p['tline'].set_data([], []), p['tstar'].set_data([], [])
        cx, cy = x + 1.2 * c, y + 1.2 * s
        p['ax'].set_xlim(cx - VIEW_W / 2, cx + VIEW_W / 2)
        p['ax'].set_ylim(cy - VIEW_H / 2, cy + VIEW_H / 2)
        mode = ('LiDAR gap follow' if r['use_gap'] else '카메라 구간 (차선 추종 대용)')
        v = 0.0 if done else r['v']
        p['info'].set_text(f"속도  {v:4.2f} m/s   (명령 {r['speed']:.2f})\n"
                           f"조향  {np.rad2deg(r['steer']):+5.1f}°\n"
                           f"모드  {mode}\n"
                           f"시간  {min(t, times[-1]):5.1f} s    s = {r['s']:5.2f} m")
        if done and ended_banner:
            res = row['result']
            msg = RESULT_KO.get(res, res)
            if res in ('collision', 'off_track'):
                msg += f"  (s = {row['col_s']} m)"
                p['banner'].get_bbox_patch().set_facecolor('#c0392b')
            else:
                p['banner'].get_bbox_patch().set_facecolor('#1e8449')
            p['banner'].set_text(msg)
            p['banner'].set_visible(True)
        else:
            p['banner'].set_visible(False)

    # ── 장면 구성: (장면, 시뮬 시작, 시뮬 끝, 배속, 자막) ──
    segs = []
    recA = {n: data[('A', n)] for n in RUNS}
    recB = {n: data[('B', n)] for n in RUNS}

    def end_t(d):
        return d['rec'][-1]['t']

    def t_at_s(d, s_target):
        for r in d['rec']:
            if r['s'] >= s_target and r['t'] > 1.0:
                return r['t']
        return end_t(d)

    # A: 전환(LiDAR) 직전부터 원본이 끝날 때까지 1배속, 이후 우리 방식이 상자 3개 지날 때까지 2배속
    a_hand = min(next((r['t'] for r in recA[n]['rec'] if r['use_gap']), 0.0) for n in RUNS)
    a0 = max(0.0, a_hand - 3.0)
    a_mid = min(end_t(recA['baseline']) + 2.5, end_t(recA['safe']))
    a_end = min(t_at_s(recA['safe'], 24.0) + 1.0, end_t(recA['safe']) + 2.0)
    capA = '장면 1 · 미션 출발 (같은 출발 자세) — 카메라 → LiDAR 전환 후 커브 · 상자 구간'
    segs.append(('A', 0.0, a0, 4.0, capA, '카메라 구간 (두 방식 같음) ×4 배속'))
    segs.append(('A', a0, a_mid, 1.0, capA, 'LiDAR 전환 · 오른쪽 커브 ×1 배속'))
    if a_end > a_mid:
        segs.append(('A', a_mid, a_end, 2.0, capA, '상자 3개 구간 ×2 배속'))
    # B: 상자 직전에서 출발, 0.6배속
    b_end = min(max(t_at_s(recB[n], 24.0) if recB[n]['row']['result'] != 'collision' else end_t(recB[n])
                    for n in RUNS) + 1.5, max(end_t(recB[n]) for n in RUNS) + 2.0)
    capB = '장면 2 · 상자 구간 직전(s = 12.5 m, LiDAR 통로)에서 출발 — 상자 처리만 비교'
    segs.append(('B', 0.0, 2.5, 0.25, capB, '첫 상자 (바깥 벽, 틈 0.60 m = 차폭 + 0.29 m) ×0.25 슬로모션'))
    segs.append(('B', 2.5, b_end, 0.6, capB, '두 번째 · 세 번째 상자 (안쪽 벽 / 커브 안쪽 벽) ×0.6 배속'))

    fps = 30
    path = os.path.join(OUT, 'compare_baseline_vs_safe.mp4')
    proc = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgba',
                             '-s', f'{W}x{H}', '-r', str(fps), '-i', '-', '-c:v', 'libx264', '-pix_fmt',
                             'yuv420p', '-crf', '20', '-preset', 'medium', '-movflags', '+faststart', path],
                            stdin=subprocess.PIPE)

    def emit(n=1):
        fig.canvas.draw()
        buf = bytes(fig.canvas.buffer_rgba())
        for _ in range(n):
            proc.stdin.write(buf)

    def card(title, subtitle, lines, sec):
        for p in panels.values():
            p['ax'].set_visible(False)
        ttl.set_text(title), sub.set_text(subtitle), foot.set_text('')
        txt = fig.text(0.5, 0.5, '\n'.join(lines), ha='center', va='center', color='#e8eaed',
                       fontsize=24, linespacing=1.8)
        emit(int(sec * fps))
        txt.remove()
        for p in panels.values():
            p['ax'].set_visible(True)

    rb, rs = recA['baseline']['row'], recA['safe']['row']
    card('구간2 LiDAR: 수업 원본 vs 우리 방식', f'f1tenth_gym 시뮬 · 맵 {MAP} · 같은 출발 자세 (seed {meta["seed"]})',
         ['빨강 = 수업 원본 (버블 → 최대 gap → 가장 먼 점, 조향 = 목표 각도)',
          '파랑 = 우리 방식 gap_safe (전처리 → 모서리 확장 → 틈 가운데 → pure pursuit 조향)',
          '초록 점 = LiDAR 스캔     ★ 분홍 = 목표점     주황 = 상자'], 5.0)
    foot.set_text('')
    for scene, t0, t1, speed, cap, note in segs:
        rec = recA if scene == 'A' else recB
        ttl.set_text(cap), sub.set_text(note)
        foot.set_text('시뮬 결과 (실차 아님) · sim_tools/make_compare_video.py')
        nfr = max(1, int(round((t1 - t0) / speed * fps)))
        for k in range(nfr):
            t = t0 + k * speed / fps
            for n in RUNS:
                draw(n, rec[n]['rec'], rec[n]['row'], t, True)
            emit()
        emit(int(1.5 * fps) if scene == 'B' or t1 == a_end else 0)   # 장면 끝 잠깐 멈춤

    def res(row):   # 장면 B 는 시간 제한(16 s)으로 끝나므로 timeout = 상자 통과
        if row['result'] in ('collision', 'off_track'):
            return f"{RESULT_KO[row['result']]} (s = {row['col_s']} m)"
        return '1바퀴 완주' if row['result'] == 'finish' else '상자 3개 통과'
    lines = [f"영상 (seed {meta['seed']}):  수업 원본  장면1 {res(data[('A', 'baseline')]['row'])} · "
             f"장면2 {res(data[('B', 'baseline')]['row'])}",
             f"우리 방식  장면1 {res(data[('A', 'safe')]['row'])} · 장면2 {res(data[('B', 'safe')]['row'])}"]
    extra = getattr(a, 'summary', None)
    card('정리', '같은 맵 track_w1.0_b0.4 · 시뮬 결과 · 자세한 수치: docs/upgrade_summary.md',
         lines + ([''] + extra.split('|') if extra else []), 7.0)
    proc.stdin.close()
    proc.wait()
    print('→', path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['record', 'render'])
    ap.add_argument('--seed', type=int, default=0, help='출발 자세 seed (= eval 의 run 번호)')
    ap.add_argument('--summary', default=None, help="마지막 카드에 넣을 줄 ('|' 로 구분)")
    a = ap.parse_args()
    record(a) if a.cmd == 'record' else render(a)


if __name__ == '__main__':
    main()
