#!/usr/bin/env python3
"""gap_safe 단독 데모 영상 (Proposal 발표용, 전체 화면 1920×1080, 1분 안팎).

  # 1) 주행 기록 (시스템 python3, venv 끔 — f110_gym 이 ~/.local)
  python3 sim_tools/make_safe_demo.py record
  # 2) 영상 (matplotlib 때문에 python3 -I)
  python3 -I sim_tools/make_safe_demo.py render
  python3 -I sim_tools/make_safe_demo.py render --short     # 발표용 25 s 안팎 → safe_demo_short.mp4

주행 = eval_gap_follow.run_once 그대로 (맵 track_w1.0_b0.4, seed 0, 1바퀴):
  normal  : 누락 없음
  drop30  : LiDAR 점 30 % 무작위 누락 (eval --dropout 0.3 --dropout-mode random 과 같음)
카메라 구간은 시뮬에서 lane_follow(카메라) 대신 '대체 주행' = 통로 중심선 pure pursuit (eval centerline_follow).
구성: 제목 → 카메라 구간(대체 주행, 빠르게) → 모드 전환 표시 → 커브 → 상자 구간 클로즈업(목표점·LiDAR 점·상자별 최소 여유)
      → 30 % 누락 상자 구간 → 정리 카드.  결과: sim_tools/results/video/safe_demo.mp4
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
CFG = os.path.join(REPO, 'team1_bringup', 'config', 'gap_safe.yaml')
MAP = 'track_w1.0_b0.4'
RUNS = {'normal': 0.0, 'drop30': 0.3}          # 이름: 점 누락 비율


# ───────────────────────── record ─────────────────────────

def record(a):
    import gym  # noqa: F401  (f110_gym 등록)
    import eval_gap_follow as ev

    mm, lf = ev.load_mode_manager_params()
    m = ev.load_map(MAP)
    cfg = ev.load_config(CFG)
    os.makedirs(OUT, exist_ok=True)
    data = {}
    for name, drop in RUNS.items():
        env = gym.make('f110_gym:f110-v0', map=m['base'], map_ext='.png', num_agents=1,
                       timestep=0.01, lidar_dist=ev.LIDAR_DIST)
        for ag in env.sim.agents:
            ag.ttc_thresh = -1e9
        args = SimpleNamespace(rate=20.0, delay=0.0, range_noise=0.0, dropout=drop, dropout_mode='random',
                               dropout_burst=5.0, mm=mm, follow_lookahead=float(lf['lookahead']),
                               wheelbase=float(lf['wheelbase']), follow_speed=1.0, section_only=False,
                               laps=1, timeout=60.0, transition_len=3.0, trace=False, start_s=None,
                               out=OUT, tag='demo', _map=MAP)
        rec = []
        row = ev.run_once(env, m, cfg, a.seed, args, record=rec)
        env.close()
        data[name] = dict(rec=rec, row=row)
        print(f"{name}: {row['result']} box={row['box1_clear']}/{row['box2_clear']}/{row['box3_clear']} "
              f"trans={row['trans_min_clearance']}", flush=True)
    data['meta'] = dict(car_front=ev.CAR_FRONT, car_rear=ev.CAR_REAR, car_w=ev.CAR_W,
                        lidar_dist=ev.LIDAR_DIST, scan_fov=ev.SCAN_FOV, scan_n=ev.SCAN_N, seed=a.seed,
                        follow_lookahead=float(lf['lookahead']))
    path = os.path.join(OUT, 'safe_demo_record.pkl')
    with open(path, 'wb') as f:
        pickle.dump(data, f)
    print('→', path)


# ───────────────────────── render ─────────────────────────

def render(a):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.patches import Polygon
    import eval_gap_follow as ev

    for f in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',):
        if os.path.exists(f):
            font_manager.fontManager.addfont(f)
    plt.rcParams['font.family'] = 'Noto Sans CJK JP'
    plt.rcParams['axes.unicode_minus'] = False

    with open(os.path.join(OUT, 'safe_demo_record.pkl'), 'rb') as f:
        data = pickle.load(f)
    meta = data['meta']
    m = ev.load_map(MAP)
    tr = m['track']
    P = tr.perimeter
    h, w = m['free'].shape
    ox, oy = m['origin']
    extent = [ox, ox + w * m['res'], oy, oy + h * m['res']]
    ang = -meta['scan_fov'] / 2 + meta['scan_fov'] / (meta['scan_n'] - 1) * np.arange(meta['scan_n'])

    def box_poly(b):
        hw = tr.width / 2
        d = tr.width * b.block
        o0, o1 = (hw - d, hw) if b.side == 'outer' else (-hw, -hw + d)
        ss = np.linspace(b.s - b.length / 2, b.s + b.length / 2, 6)
        return np.array([tr.to_world(s, o0)[:2] for s in ss] + [tr.to_world(s, o1)[:2] for s in ss[::-1]])
    boxes = [box_poly(b) for b in tr.boxes]
    box_s = [b.s for b in tr.boxes]
    cam = np.array([tr.to_world(s)[:2] for s in np.linspace(*tr.break_s, 40)])

    W, H, DPI = 1920, 1080, 100
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor='#111418')
    ttl = fig.text(0.5, 0.955, '', ha='center', va='center', color='white', fontsize=26, weight='bold')
    sub = fig.text(0.5, 0.908, '', ha='center', va='center', color='#c8ccd2', fontsize=17)
    foot = fig.text(0.5, 0.025, '', ha='center', va='center', color='#8a9099', fontsize=13)
    AX = [0.015, 0.06, 0.765, 0.815]           # 오른쪽 0.79~0.985 = 사이드바
    ax = fig.add_axes(AX)
    ASPECT = (AX[2] * W) / (AX[3] * H)
    ax.set_facecolor('#111418')
    ax.imshow(~m['free'], cmap='gray_r', vmin=-0.2, vmax=1.6, extent=extent, interpolation='nearest')
    ax.plot(*cam.T, color='gold', lw=30, alpha=0.15, solid_capstyle='butt')
    for i, bp in enumerate(boxes):
        ax.add_patch(Polygon(bp, closed=True, fc='#ff9f1c', ec='#ffd08a', lw=1.5, zorder=3))
    ax.set_xticks([]), ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_color('#4fb3ff'), sp.set_linewidth(3)
    BLUE = '#4fb3ff'
    traj, = ax.plot([], [], color=BLUE, lw=3, alpha=0.9, zorder=4)
    scan = ax.scatter([], [], s=16, c='#7CFC9A', alpha=0.9, zorder=5, lw=0)
    car = Polygon(np.zeros((4, 2)), closed=True, fc=BLUE, ec='white', lw=2, zorder=7)
    ax.add_patch(car)
    tline, = ax.plot([], [], color='#ff3df5', lw=2.5, ls='--', zorder=6)
    tstar, = ax.plot([], [], marker='*', ms=30, color='#ff3df5', mec='white', mew=1.2, zorder=8)
    clr_line, = ax.plot([], [], color='#ffef5a', lw=2, zorder=9)
    box_lbl = [ax.text(*bp.mean(0), '', ha='center', va='center', color='white', fontsize=15, weight='bold',
                       zorder=12, clip_on=True, bbox=dict(fc='#b35c00', ec='white', alpha=0.9, pad=4)) for bp in boxes]
    tag = ax.text(0.012, 0.975, '', transform=ax.transAxes, va='top', color='white', fontsize=17, weight='bold',
                  bbox=dict(fc=BLUE, ec='none', alpha=0.9, pad=5), zorder=15)
    SX = 0.795
    info = fig.text(SX, 0.865, '', va='top', color='white', fontsize=18, linespacing=1.6,
                    bbox=dict(fc='#1d232b', ec='#4fb3ff', lw=1.5, pad=8))
    boxes_t = fig.text(SX, 0.60, '', va='top', color='white', fontsize=18, linespacing=1.6,
                       bbox=dict(fc='#1d232b', ec='#ff9f1c', lw=1.5, pad=8))
    banner = ax.text(0.5, 0.86, '', transform=ax.transAxes, ha='center', va='center', color='white',
                     fontsize=30, weight='bold', zorder=20, bbox=dict(fc='#8e44ad', ec='white', lw=2, pad=10))
    mini = fig.add_axes([SX, 0.07, 0.19, 0.27])
    mini.imshow(~m['free'], cmap='gray_r', vmin=-0.2, vmax=1.6, extent=extent)
    mini.plot(*cam.T, color='gold', lw=4, alpha=0.5)
    for bp in boxes:
        mini.add_patch(Polygon(bp, closed=True, fc='#ff9f1c', ec='none'))
    mini.set_xlim(extent[0] + 1.2, extent[1] - 1.2), mini.set_ylim(extent[2] + 1.2, extent[3] - 1.2)
    mini.set_xticks([]), mini.set_yticks([])
    mtraj, = mini.plot([], [], color=BLUE, lw=1.5)
    mdot, = mini.plot([], [], 'o', color=BLUE, mec='white', ms=7)

    F, R, CW, LD = meta['car_front'], meta['car_rear'], meta['car_w'], meta['lidar_dist']
    body = np.array([[F, CW / 2], [F, -CW / 2], [-R, -CW / 2], [-R, CW / 2]])
    FOOT = ev.FOOT

    def nearest_wall(x, y, yaw):
        """차 외곽 점 중 벽거리 최소인 점과 그 벽 픽셀 위치 (노란 선 표시용)."""
        c, s = np.cos(yaw), np.sin(yaw)
        X = x + c * FOOT[:, 0] - s * FOOT[:, 1]
        Y = y + s * FOOT[:, 0] + c * FOOT[:, 1]
        r, cc = ev.to_pix(m, X, Y)
        d = m['wall_dist'][r, cc]
        i = int(np.argmin(d))
        # 가장 가까운 벽 픽셀 찾기 (반경 d 안)
        rad = int(np.ceil(d[i] / m['res'])) + 2
        r0, c0 = r[i], cc[i]
        sl = (~m['free'])[max(0, r0 - rad):r0 + rad + 1, max(0, c0 - rad):c0 + rad + 1]
        rr, ccc = np.nonzero(sl)
        if rr.size == 0:
            return float(d[i]), None
        rr = rr + max(0, r0 - rad)
        ccc = ccc + max(0, c0 - rad)
        k = int(np.argmin((rr - r0) ** 2 + (ccc - c0) ** 2))
        wx = ox + (ccc[k] + 0.5) * m['res']
        wy = oy + (h - 1 - rr[k] + 0.5) * m['res']
        return float(d[i]), ((X[i], wx), (Y[i], wy))

    def box_of(s_val):
        for j, bs in enumerate(box_s):
            if abs((s_val + ev.FOOT_X - bs + P / 2) % P - P / 2) <= ev.BOX_WINDOW:
                return j
        return None

    def cm(v):
        return f'{v * 100:.1f} cm'

    state = {}

    def draw(name, t, view_w, show_clear, label, mode_note):
        d = data[name]
        rec, row = d['rec'], d['row']
        times = np.array([r['t'] for r in rec])
        j = int(np.clip(np.searchsorted(times, t, side='right') - 1, 0, len(rec) - 1))
        r = rec[j]
        x, y, yaw = r['x'], r['y'], r['yaw']
        c, s = np.cos(yaw), np.sin(yaw)
        car.set_xy(body @ np.array([[c, -s], [s, c]]).T + [x, y])
        # 지나온 궤적은 이번 장면 시작부터
        j0 = state.get('j0', 0)
        xs = [q['x'] for q in rec[j0:j + 1]]
        ys = [q['y'] for q in rec[j0:j + 1]]
        traj.set_data(xs, ys)
        mtraj.set_data([q['x'] for q in rec[:j + 1]], [q['y'] for q in rec[:j + 1]])
        mdot.set_data([x], [y])
        lx, ly = x + LD * c, y + LD * s
        sc = r['scan'].astype(float)
        ok = (sc > 0.05) & (sc < 9.5)
        scan.set_offsets(np.c_[lx + sc[ok] * np.cos(yaw + ang[ok]), ly + sc[ok] * np.sin(yaw + ang[ok])])
        if r['alpha'] is not None:
            dd = min(r['tdist'], 9.5)
            gx, gy = lx + dd * np.cos(yaw + r['alpha']), ly + dd * np.sin(yaw + r['alpha'])
            tline.set_data([lx, gx], [ly, gy]), tstar.set_data([gx], [gy])
        else:
            # 대체 주행: 중심선 위 lookahead 점
            sv = float(tr.to_track(x, y)[0])
            gx, gy, _ = tr.to_world(sv + meta['follow_lookahead'], 0.0)
            tline.set_data([x, gx], [y, gy]), tstar.set_data([gx], [gy])
        tline.set_color('#ff3df5' if r['use_gap'] else '#ffd23f')
        tstar.set_color('#ff3df5' if r['use_gap'] else '#ffd23f')
        # 화면 창
        vh = view_w / ASPECT
        cx, cy = x + 0.25 * view_w * c, y + 0.25 * view_w * s
        ax.set_xlim(cx - view_w / 2, cx + view_w / 2), ax.set_ylim(cy - vh / 2, cy + vh / 2)
        # 여유
        clr, seg = nearest_wall(x, y, yaw)
        jb = box_of(r['s'])
        if show_clear and seg is not None:
            clr_line.set_data(*seg)
        else:
            clr_line.set_data([], [])
        mins = state.setdefault('box_min', [np.inf] * 3)
        if jb is not None:
            mins[jb] = min(mins[jb], clr)
        passed = state.setdefault('passed', [False] * 3)
        for k, bs in enumerate(box_s):
            if (r['s'] + ev.FOOT_X - bs + P / 2) % P - P / 2 > ev.BOX_WINDOW and np.isfinite(mins[k]):
                passed[k] = True
        lines = []
        for k in range(3):
            v = row[f'box{k + 1}_clear']
            if passed[k] and v != '':
                lines.append(f'상자{k + 1}  {cm(float(v))}')
                box_lbl[k].set_text(f'상자{k + 1}\n{cm(float(v))}')
            elif jb == k:
                lines.append(f'상자{k + 1}  {cm(mins[k])}  (지나는 중)')
                box_lbl[k].set_text(f'상자{k + 1}')
            else:
                lines.append(f'상자{k + 1}  -')
                box_lbl[k].set_text(f'상자{k + 1}')
        boxes_t.set_text('상자별 최소 여유\n' + '\n'.join(lines))
        boxes_t.set_visible(show_clear)
        mode = ('LiDAR gap follow' if r['use_gap'] else '카메라 구간 (시뮬: 대체 주행)')
        mode = mode.replace(' (', '\n        (')
        info.set_text(f"속도  {r['v']:4.2f} m/s\n조향  {np.rad2deg(r['steer']):+5.1f}°\n모드  {mode}\n"
                      f"벽까지  {cm(clr)}" + (f"\n{mode_note}" if mode_note else ''))
        tag.set_text(label)
        return r

    fps = 30
    path = os.path.join(OUT, 'safe_demo_short.mp4' if a.short else 'safe_demo.mp4')
    proc = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgba',
                             '-s', f'{W}x{H}', '-r', str(fps), '-i', '-', '-c:v', 'libx264', '-pix_fmt',
                             'yuv420p', '-crf', '20', '-preset', 'medium', '-movflags', '+faststart', path],
                            stdin=subprocess.PIPE)
    nframes = [0]

    def emit(n=1):
        fig.canvas.draw()
        buf = bytes(fig.canvas.buffer_rgba())
        for _ in range(n):
            proc.stdin.write(buf)
        nframes[0] += n

    def card(title, subtitle, lines, sec, size=24):
        for o in (ax, mini, info, boxes_t):
            o.set_visible(False)
        ttl.set_text(title), sub.set_text(subtitle), foot.set_text('')
        txt = fig.text(0.5, 0.48, '\n'.join(lines), ha='center', va='center', color='#e8eaed',
                       fontsize=size, linespacing=1.9)
        emit(int(sec * fps))
        txt.remove()
        for o in (ax, mini, info):
            o.set_visible(True)

    def t_at_s(name, s_target, after=0.0):
        for r in data[name]['rec']:
            if r['t'] >= after and r['s'] >= s_target and r['s'] < s_target + 5:
                return r['t']
        return data[name]['rec'][-1]['t']

    def render_short(play, draw, emit, card, t_at_s, LABEL, target_sec):
        """발표용 짧은 버전 (~target_sec 초): 카메라 구간 생략(자막 1초) → 모드 전환 2.5초 → 커브 빠르게
        → 상자 구간 클로즈업(배속은 전체 길이에 맞춰 0.6~1.2) → 1초 멈춤. 30 % 누락·정리 카드 없음."""
        nm = 'normal'
        rec = data[nm]['rec']
        t_hand = next(r['t'] for r in rec if r['use_gap'])
        t_box0 = t_at_s(nm, 12.6, t_hand)
        t_box1 = t_at_s(nm, 23.6, t_box0)
        cap = '구간2 LiDAR 상자 회피 — gap_safe (f1tenth_gym 시뮬, 실차 아님)'
        state.clear(); state['j0'] = int(np.searchsorted([r['t'] for r in rec], t_hand))
        card('', '', ['카메라 구간 이후'], 1.0, size=34)
        # 모드 전환 2.5 초: 1.5 초 멈춤 + 1 초 진행
        banner.set_text('모드 전환: 카메라 → LiDAR')
        banner.set_visible(True)
        draw(nm, t_hand, 5.5, False, LABEL, '')
        ttl.set_text(cap), sub.set_text(f'mode_manager: 좌우 벽 0.8 m 안 5스캔 연속 (s = {data[nm]["row"]["handover_s"]} m)')
        foot.set_text('맵 track_w1.0_b0.4 · sim_tools/make_safe_demo.py --short')
        emit(int(1.5 * fps))
        play(nm, t_hand, t_hand + 1.0, 1.0, 5.5, 5.5, cap, sub.get_text(), False, LABEL)
        banner.set_visible(False)
        curve_speed = 4.0
        curve_sec = (t_box0 - t_hand - 1.0) / curve_speed
        play(nm, t_hand + 1.0, t_box0, curve_speed, 5.5, 4.2, cap, f'커브 ×{curve_speed:.0f} 배속', False, LABEL)
        hold = 1.0
        box_sec = target_sec - 1.0 - 2.5 - curve_sec - hold
        speed = float(np.clip((t_box1 - t_box0) / max(box_sec, 1.0), 0.6, 1.2))
        play(nm, t_box0, t_box1, speed, 4.2, 4.2, cap,
             f'상자 구간 ×{speed:.1f} 배속 — 상자 1 바깥 벽 / 상자 2 안쪽 벽 / 상자 3 커브 안쪽 벽', True, LABEL)
        emit(int(hold * fps))

    def play(name, t0, t1, speed, view0, view1, cap, note, show_clear, label, mode_note=''):
        ttl.set_text(cap), sub.set_text(note)
        foot.set_text('f1tenth_gym 시뮬 결과 (실차 아님) · 맵 track_w1.0_b0.4 · sim_tools/make_safe_demo.py')
        n = max(1, int(round((t1 - t0) / speed * fps)))
        for k in range(n):
            u = k / max(1, n - 1)
            draw(name, t0 + k * speed / fps, view0 + (view1 - view0) * u, show_clear, label, mode_note)
            emit()

    LABEL = '우리 방식 gap_safe  (pp_lookahead_max 1.5, 최고 1.0 m/s)'
    if a.short:
        render_short(play, draw, emit, card, t_at_s, LABEL, a.target_sec)
        proc.stdin.close()
        proc.wait()
        print('→', path, f'{nframes[0] / fps:.1f} s')
        return
    card('구간2 LiDAR 상자 회피 — gap_safe', 'f1tenth_gym 시뮬 · 맵 track_w1.0_b0.4 (통로 1.0 m, 상자 3개, 상자 옆 틈 0.60 m)',
         ['초록 점 = LiDAR 스캔      ★ 분홍 = gap follow 목표점      주황 = 상자',
          '노란 선 = 차 외곽 ↔ 가장 가까운 벽 (여유)',
          '카메라 구간은 시뮬에서 lane_follow 대신 대체 주행 (통로 중심선 추종, ★ 노랑)'], 5.0)

    # ── 장면 1: 누락 없음 ──
    nm = 'normal'
    rec = data[nm]['rec']
    t_hand = next(r['t'] for r in rec if r['use_gap'])
    t_box0 = t_at_s(nm, 12.6, t_hand)
    t_box1 = t_at_s(nm, 23.6, t_box0)
    cap1 = '장면 1 · 한 바퀴의 LiDAR 구간 (점 누락 없음)'
    state.clear(); state['j0'] = 0
    play(nm, 0.0, t_hand - 0.05, 5.0, 7.0, 7.0, cap1, '카메라 구간 (시뮬: 대체 주행) ×5 배속', False, LABEL)
    # 모드 전환 순간
    banner.set_text('모드 전환: 카메라 → LiDAR  (좌우 벽 0.8 m 안, 5스캔 연속)')
    banner.set_visible(True)
    draw(nm, t_hand, 7.0, False, LABEL, '')
    ttl.set_text(cap1), sub.set_text(f'mode_manager 전환 (s = {data[nm]["row"]["handover_s"]} m)')
    emit(int(2.0 * fps))
    play(nm, t_hand, t_box0, 2.0, 7.0, 4.2, cap1, '전환 직후 오른쪽 커브 ×2 배속', False, LABEL)
    banner.set_visible(False)
    play(nm, t_box0, t_box1, 0.6, 4.2, 4.2, cap1, '상자 구간 클로즈업 ×0.6 배속 — 상자 1 바깥 벽 / 상자 2 안쪽 벽 / 상자 3 커브 안쪽 벽',
         True, LABEL)
    emit(int(2.0 * fps))

    # ── 장면 2: 30 % 누락 ──
    nm = 'drop30'
    rec = data[nm]['rec']
    th = next(r['t'] for r in rec if r['use_gap'])
    b0 = t_at_s(nm, 12.6, th)
    b1 = t_at_s(nm, 23.6, b0)
    for lb in box_lbl:
        lb.set_text('')
    state.clear()
    state['j0'] = int(np.searchsorted([r['t'] for r in rec], b0))
    play(nm, b0, b1, 1.0, 4.2, 4.2, '장면 2 · LiDAR 점 30 % 무작위 누락에서도 상자 구간 통과',
         '스캔마다 점 30 %를 0(무효)으로 — 짧은 구멍 보간 + NaN 무시 중간값으로 처리 ×1 배속', True,
         '우리 방식 gap_safe  ·  점 30 % 누락', '')
    emit(int(2.0 * fps))

    # ── 정리 ──
    s = a.stats.split('|') if a.stats else []
    card('정리 (시뮬)', '맵 track_w1.0_b0.4 · 출발 자세 랜덤 5회 · 자세한 수치: docs/upgrade_summary.md',
         s + ['',
              '핵심 기법',
              '① 틈 = 실제 폭(m) 기준, 목표 = 틈 가운데   ② 끊김점마다 모서리 확장 0.20m (차 반폭 0.155m + 여유 약 4.5cm)',
              '③ pure pursuit 조향 (lookahead ≤ 1.5 m, 뒷축 기준)   ④ 무효 점 NaN 처리 + 짧은 구멍만 보간',
              '⑤ 옆 벽 거리 감속 · 조향 변화량 제한'], 8.0, size=22)
    proc.stdin.close()
    proc.wait()
    print('→', path, f'{nframes[0] / fps:.1f} s')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['record', 'render'])
    ap.add_argument('--seed', type=int, default=0, help='출발 자세 seed (= eval 의 run 번호)')
    ap.add_argument('--stats', default=None, help="정리 카드 수치 줄 ('|' 로 구분)")
    ap.add_argument('--short', action='store_true', help='발표용 짧은 버전 → safe_demo_short.mp4')
    ap.add_argument('--target-sec', type=float, default=25.0, help='--short 목표 길이 [s]')
    a = ap.parse_args()
    record(a) if a.cmd == 'record' else render(a)


if __name__ == '__main__':
    main()
