#!/usr/bin/env python3
"""Gap follow 자동 평가 — ROS 없이 f1tenth_gym 을 직접 step 하며 gap_follow.core.compute_drive 호출.

  python3 sim_tools/eval_gap_follow.py -n 10 --tag baseline --overrides team1_bringup/config/sim_baseline.yaml
  python3 sim_tools/eval_gap_follow.py -n 10 --tag all_on --overrides team1_bringup/config/sim_all_on.yaml \
      --set disparity_margin=0.05
  (시스템 파이썬, venv 끄고. f110_gym 이 ~/.local 에 있으므로 python3 -I 쓰면 안 됨)

파라미터: team1_bringup/config/params.yaml 의 gap_follow 섹션 → --overrides yaml → --set key=value 순으로 덮어씀.
결과: sim_tools/results/<tag>.csv (주행 1회 = 1행) + 콘솔 요약.

주행 1회:
  - 출발 자세를 (s, off, yaw) 조금씩 랜덤화 (seed = run 번호) → 같은 설정도 매회 조금 다름
  - 제어 주기 = --rate Hz (실차 LiDAR 20Hz), 물리 step 0.01s
  - 강건성 옵션: --range-noise σ[m], --dropout 비율(0으로 바꿈), --delay 제어 지연[s]
  - 기본은 LiDAR 구간 평가 (실차 mode_manager 전환 재현):
      1) 카메라 구간(벽 없음) 시작 + --camera-lead 에서 출발, 통로 중심선 pure pursuit 로 주행
         (lane_follow 대용. lookahead/wheelbase 는 params.yaml lane_follow 값, 속도 --follow-speed)
      2) mode_manager.switch_logic 그대로: 좌·우(±90°±10°) 최소 거리가 둘 다 wall_dist_thresh 안인
         스캔이 enter_count 번 연속이면 LIDAR → 그때부터 gap follow (파라미터는 params.yaml mode_manager)
      3) LiDAR 구간을 지나 다음 카메라 구간 시작에 닿으면 완주. lap 시간 = LiDAR 제어 시작부터
      LiDAR 로 넘어간 뒤 VISION 으로 돌아가는 경우는 mode_drops 로 기록만 하고 gap follow 를 계속함.
    --no-handover: 카메라 구간 끝에서 바로 gap follow (구 방식). --full-lap: 출발점 기준 한 바퀴.
  - 종료: 완주 / 충돌 / 역주행 / 3초 정지 / --timeout
충돌 판정: 차 외곽(0.58x0.31m) 샘플점이 맵 벽 픽셀에 닿으면 충돌 (gym 내장 TTC 판정은 끔).
"""

import argparse
import csv
import os
import sys
import time
from collections import deque

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, 'gap_follow'))

from gap_follow.core import GapFollowConfig, compute_drive, limit_steer_rate  # noqa: E402
from track import Box, Track  # noqa: E402

sys.path.insert(0, os.path.join(REPO, 'mode_manager'))
from mode_manager.switch_logic import LIDAR, VISION, SectionSwitcher, sector_min  # noqa: E402

MAPS = os.path.join(REPO, 'team1_bringup', 'maps')
PARAMS = os.path.join(REPO, 'team1_bringup', 'config', 'params.yaml')
CAR_L, CAR_W = 0.58, 0.31             # ⚠ 임시값 = f1tenth_gym 기본 차 크기 (실차 실측 전)
SCAN_FOV, SCAN_N = 4.7, 1080          # f1tenth_gym 기본 LiDAR
LIDAR_DIST = 0.275                    # f1tenth_gym_ros sim.yaml scan_distance_to_base_link


# ───────────────────────── 설정 ─────────────────────────

def parse_value(v):
    low = v.lower()
    if low in ('true', 'false'):
        return low == 'true'
    try:
        return int(v)
    except ValueError:
        pass
    try:
        return float(v)
    except ValueError:
        return v


def load_config(overrides=None, sets=()):
    with open(PARAMS) as f:
        d = dict(yaml.safe_load(f)['gap_follow']['ros__parameters'])
    if overrides:
        with open(overrides) as f:
            d.update(yaml.safe_load(f)['gap_follow']['ros__parameters'])
    for kv in sets:
        k, v = kv.split('=', 1)
        if k not in {f for f in GapFollowConfig.__dataclass_fields__}:
            raise SystemExit(f'알 수 없는 파라미터: {k}')
        d[k] = parse_value(v)
    return GapFollowConfig.from_dict(d)


def load_mode_manager_params():
    with open(PARAMS) as f:
        y = yaml.safe_load(f)
    return dict(y['mode_manager']['ros__parameters']), dict(y['lane_follow']['ros__parameters'])


def load_map(name):
    base = name if os.path.isabs(name) else os.path.join(MAPS, name)
    with open(base + '.yaml') as f:
        my = yaml.safe_load(f)
    img = np.array(Image.open(base + '.png').convert('L'))
    free = img > 128                                   # f1tenth_gym 과 같은 기준
    res = float(my['resolution'])
    origin = my['origin'][:2]
    track = None
    if os.path.exists(base + '_meta.yaml'):
        with open(base + '_meta.yaml') as f:
            m = yaml.safe_load(f)
        track = Track(width=m['width'], L=m['L'], R=m['R'], wall_t=m['wall_t'],
                      break_frac=m['break_frac'], room_margin=m['room_margin'],
                      boxes=[Box(**b) for b in m['boxes']])
        track.start = m['start']
        track.break_s = m.get('break_s')
        track.lidar_start = m.get('lidar_start')
        track.gap_minus_car = m.get('gap_minus_car')
    return dict(base=base, free=free, res=res, origin=origin,
                wall_dist=distance_transform_edt(free) * res, track=track)


# ───────────────────────── 기하 ─────────────────────────

_gx, _gy = np.meshgrid(np.linspace(-CAR_L / 2, CAR_L / 2, 9), np.linspace(-CAR_W / 2, CAR_W / 2, 5))
FOOT = np.c_[_gx.ravel(), _gy.ravel()]
FOOT = FOOT[(np.abs(FOOT[:, 0]) == CAR_L / 2) | (np.abs(FOOT[:, 1]) == CAR_W / 2)]  # 외곽만


def to_pix(m, x, y):
    h, w = m['free'].shape
    c = np.clip(((np.asarray(x) - m['origin'][0]) / m['res']).astype(int), 0, w - 1)
    r = np.clip(h - 1 - ((np.asarray(y) - m['origin'][1]) / m['res']).astype(int), 0, h - 1)
    return r, c


def footprint_hit(m, x, y, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    X = x + c * FOOT[:, 0] - s * FOOT[:, 1]
    Y = y + s * FOOT[:, 0] + c * FOOT[:, 1]
    r, cc = to_pix(m, X, Y)
    return not m['free'][r, cc].all()


def footprint_clearance(m, x, y, yaw):
    """차 외곽에서 가장 가까운 벽까지 거리 (외곽 점들의 벽거리 최소값)."""
    c, s = np.cos(yaw), np.sin(yaw)
    X = x + c * FOOT[:, 0] - s * FOOT[:, 1]
    Y = y + s * FOOT[:, 0] + c * FOOT[:, 1]
    r, cc = to_pix(m, X, Y)
    return float(m['wall_dist'][r, cc].min())


# ───────────────────────── 주행 1회 ─────────────────────────

def centerline_follow(tr, x, y, yaw, lookahead, wheelbase, max_steer):
    """카메라 차선 추종(lane_follow) 대용: 통로 중심선 위 lookahead 앞 점을 pure pursuit."""
    s, _ = tr.to_track(x, y)
    gx, gy, _ = tr.to_world(float(s) + lookahead, 0.0)
    dx, dy = gx - x, gy - y
    ly = -np.sin(yaw) * dx + np.cos(yaw) * dy          # 차 기준 왼쪽(+)
    ld2 = max(dx * dx + dy * dy, 1e-6)
    return float(np.clip(np.arctan2(2.0 * wheelbase * ly, ld2), -max_steer, max_steer))


def wall_sides(scan, ang_min, ang_inc, mm):
    """mode_manager_node 와 같은 방식: 좌/우 섹터 최소 거리."""
    kw = dict(range_min=0.0, range_max=30.0)
    left = sector_min(scan, ang_min, ang_inc, mm['left_angle_deg'], mm['sector_half_width_deg'], **kw)
    right = sector_min(scan, ang_min, ang_inc, mm['right_angle_deg'], mm['sector_half_width_deg'], **kw)
    return left, right


def run_once(env, m, cfg, run, a):
    rng = np.random.default_rng(run)
    tr = m['track']
    P = tr.perimeter if tr else None
    handover = bool(tr and tr.break_s and not a.full_lap and not a.no_handover)
    goal = None
    if tr is not None:
        if a.full_lap or not tr.break_s:
            base_s, goal = tr.start['s'], a.laps * P
        elif handover:
            # 카메라 구간 안에서 출발 → 중심선 추종 → mode_manager 조건 만족 시 LiDAR 제어
            # → 다음 카메라 구간 시작에 닿으면 완주
            base_s = tr.break_s[0] + a.camera_lead
            goal = (tr.break_s[0] - base_s) % P
        else:
            # (구) 카메라 구간 끝에서 바로 LiDAR 제어
            base_s = tr.lidar_start['s']
            goal = (tr.break_s[0] - base_s) % P
        s0 = base_s + rng.uniform(-0.3, 0.3)
        goal += base_s - s0
        off0 = rng.uniform(-0.1, 0.1) * tr.width
        sx, sy, syaw = tr.to_world(s0, off0)
        syaw += np.deg2rad(rng.uniform(-5, 5))
    else:
        sx, sy, syaw = a.start
    obs, _, done, _ = env.reset(np.array([[sx, sy, syaw]]))

    ang_inc = SCAN_FOV / (SCAN_N - 1)
    ang_min = -SCAN_FOV / 2
    dt = 0.01
    ctrl_every = max(1, int(round(1.0 / (a.rate * dt))))
    delay_steps = int(round(a.delay / dt))
    cmd_queue = deque()                 # (적용 시각 step, steer, speed)
    steer_cmd, speed_cmd = 0.0, 0.0
    prev_steer = 0.0
    steers, cb_ms = [], []
    trace = []
    min_clear = np.inf
    max_steer = np.deg2rad(cfg.max_steering_angle_deg)

    mm = a.mm
    sw = SectionSwitcher(wall_dist_thresh=mm['wall_dist_thresh'], enter_count=mm['enter_count'],
                         exit_count=mm['exit_count'], allow_return=mm['allow_return'],
                         initial=VISION if handover else LIDAR)
    t_lidar, s_lidar, prog_lidar = None, None, None
    n_drop, drop_s = 0, ''
    lidar_mode = not handover

    progress = 0.0
    s_prev = tr.to_track(sx, sy)[0] if tr else None
    lap_marks = []
    result = 'timeout'
    col_xy = (np.nan, np.nan)
    col_s = np.nan
    stall_t = 0.0
    t = 0.0
    max_steps = int(a.timeout / dt)

    for k in range(max_steps):
        x, y, yaw = obs['poses_x'][0], obs['poses_y'][0], obs['poses_theta'][0]
        if k % ctrl_every == 0:
            scan = np.asarray(obs['scans'][0], dtype=float).copy()
            if a.range_noise > 0:
                scan += rng.normal(0.0, a.range_noise, scan.size)
            if a.dropout > 0:
                scan[rng.random(scan.size) < a.dropout] = 0.0
            if handover:
                prev_mode = sw.mode
                mode = sw.update(*wall_sides(scan, ang_min, ang_inc, mm))
                if mode == LIDAR and t_lidar is None:
                    t_lidar, s_lidar, prog_lidar = t, float(tr.to_track(x, y)[0]), progress
                if prev_mode == LIDAR and mode == VISION:
                    n_drop += 1             # LiDAR 구간 안에서 벽을 놓쳐 VISION 으로 돌아감
                    if drop_s == '':
                        drop_s = round(float(tr.to_track(x, y)[0]), 2)
                # 한 번 LiDAR 로 넘어가면 끝까지 gap follow (LiDAR 구간엔 노란 차선이 없으므로
                # VISION 복귀는 횟수만 기록하고 중심선 추종으로 대신하지 않음)
                lidar_mode = t_lidar is not None
            if lidar_mode:
                t0 = time.perf_counter()
                st, sp, _ = compute_drive(scan, ang_min, ang_inc, cfg, range_min=0.0, range_max=30.0)
                if cfg.use_steer_rate_limit:
                    st = limit_steer_rate(prev_steer, st, np.deg2rad(cfg.max_steer_rate_deg),
                                          ctrl_every * dt)
                cb_ms.append((time.perf_counter() - t0) * 1e3)
                steers.append(st)
            else:
                st = centerline_follow(tr, x, y, yaw, a.follow_lookahead, a.wheelbase, max_steer)
                sp = a.follow_speed
            prev_steer = st
            cmd_queue.append((k + delay_steps, st, sp))
        while cmd_queue and cmd_queue[0][0] <= k:
            _, steer_cmd, speed_cmd = cmd_queue.popleft()

        obs, _, done, _ = env.step(np.array([[steer_cmd, speed_cmd]]))
        x, y, yaw = obs['poses_x'][0], obs['poses_y'][0], obs['poses_theta'][0]
        t = (k + 1) * dt
        min_clear = min(min_clear, footprint_clearance(m, x, y, yaw))
        if a.trace and k % 5 == 0:
            trace.append((t, x, y, yaw, obs['linear_vels_x'][0], steer_cmd, speed_cmd,
                          1 if lidar_mode else 0))

        if footprint_hit(m, x, y, yaw):
            result = 'collision'
            col_xy = (x, y)
            if tr:
                col_s = float(tr.to_track(x, y)[0])
            break

        if tr:
            s = float(tr.to_track(x, y)[0])
            ds = s - s_prev
            ds = (ds + P / 2) % P - P / 2       # 둘레 경계 넘는 것 처리
            progress += ds
            s_prev = s
            if progress < -1.0:
                result = 'reverse'
                break
            if a.full_lap and progress >= (len(lap_marks) + 1) * P:
                lap_marks.append(t)
            if progress >= goal:
                if not a.full_lap:
                    lap_marks.append(t - (t_lidar or 0.0))   # LiDAR 제어 시작부터 시간
                result = 'finish' if lidar_mode else 'no_handover'
                break
        stall_t = stall_t + dt if abs(obs['linear_vels_x'][0]) < 0.05 else 0.0
        if stall_t > 3.0:
            result = 'stall'
            break

    if a.trace:
        trace.append((t, x, y, yaw, obs['linear_vels_x'][0], steer_cmd, speed_cmd,
                      1 if lidar_mode else 0))  # 마지막(충돌) 자세
        np.savetxt(os.path.join(a.out, f'{a.tag}_{a._map}_{run}_trace.csv'), np.array(trace),
                   delimiter=',', header='t,x,y,yaw,v,steer_cmd,speed_cmd,lidar',
                   comments='', fmt='%.4f')
    lap_times = np.diff([0.0] + lap_marks).tolist() if a.full_lap else lap_marks
    st = np.asarray(steers)
    dsteer = np.abs(np.diff(st)) if st.size > 1 else np.zeros(1)
    lidar_prog = progress - prog_lidar if prog_lidar is not None else 0.0
    return dict(
        result=result, finished=int(result == 'finish'), laps_done=len(lap_marks),
        lap1_time=round(lap_times[0], 3) if lap_times else '',
        best_lap=round(min(lap_times), 3) if lap_times else '',
        sim_time=round(t, 2), progress_m=round(progress, 2),
        handover_s=round(s_lidar, 2) if s_lidar is not None else '',
        handover_t=round(t_lidar, 2) if t_lidar is not None else '',
        lidar_progress_m=round(lidar_prog, 2),
        mode_drops=n_drop, first_drop_s=drop_s,
        col_x=round(col_xy[0], 3) if result == 'collision' else '',
        col_y=round(col_xy[1], 3) if result == 'collision' else '',
        col_s=round(col_s, 2) if result == 'collision' and tr else '',
        col_in_lidar=int(lidar_mode) if result == 'collision' else '',
        min_clearance=round(min_clear, 3),
        steer_rate_mean=round(float(np.rad2deg(dsteer.mean()) * a.rate), 2),   # [deg/s] LiDAR 제어 중
        steer_step_max=round(float(np.rad2deg(dsteer.max())), 2),              # [deg/주기]
        cb_ms_mean=round(float(np.mean(cb_ms)), 3) if cb_ms else '',
        start_x=round(sx, 3), start_y=round(sy, 3), start_yaw=round(syaw, 3))


# ───────────────────────── main ─────────────────────────

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--maps', nargs='+',
                    default=['track_w0.8_b0.4', 'track_w1.0_b0.4', 'track_w1.2_b0.4'],
                    help='기본 = 막는 비율 0.4 (기본 시험). b0.5 는 한계 시험')
    ap.add_argument('-n', '--runs', type=int, default=10)
    ap.add_argument('--laps', type=int, default=1, help='--full-lap 일 때 바퀴 수')
    ap.add_argument('--full-lap', action='store_true',
                    help='벽 없는 카메라 구간까지 LiDAR 로 한 바퀴 (기본: LiDAR 구간만 = 카메라 구간 끝→시작)')
    ap.add_argument('--timeout', type=float, default=120.0, help='[s] 주행 1회 최대 시뮬 시간')
    ap.add_argument('--rate', type=float, default=20.0, help='[Hz] 제어 주기 (실차 LiDAR 20Hz)')
    ap.add_argument('--range-noise', type=float, default=0.0, help='[m] 거리 노이즈 표준편차')
    ap.add_argument('--dropout', type=float, default=0.0, help='점 누락 비율 (0으로 바꿈)')
    ap.add_argument('--delay', type=float, default=0.0, help='[s] 제어 지연')
    ap.add_argument('--overrides', default=None)
    ap.add_argument('--set', nargs='*', default=[], metavar='KEY=VAL')
    ap.add_argument('--no-handover', action='store_true',
                    help='(구 방식) 카메라 구간 끝에서 바로 LiDAR 제어 시작')
    ap.add_argument('--camera-lead', type=float, default=1.0,
                    help='[m] 카메라 구간 시작에서 이만큼 뒤에서 출발 (중심선 추종)')
    ap.add_argument('--follow-speed', type=float, default=1.0, help='[m/s] 중심선 추종 속도')
    ap.add_argument('--tag', default='run')
    ap.add_argument('--trace', action='store_true', help='주행마다 궤적 csv 저장 (그림용)')
    ap.add_argument('--out', default=os.path.join(HERE, 'results'))
    ap.add_argument('--start', type=float, nargs=3, default=[0.0, 0.0, 0.0],
                    help='meta 없는 맵의 출발 자세 x y yaw')
    a = ap.parse_args()

    import gym  # f110_gym 등록 (시스템 파이썬)
    cfg = load_config(a.overrides, a.set)
    a.mm, lf = load_mode_manager_params()
    a.follow_lookahead = float(lf['lookahead'])
    a.wheelbase = float(lf['wheelbase'])
    os.makedirs(a.out, exist_ok=True)
    out_csv = os.path.join(a.out, f'{a.tag}.csv')
    rows = []
    for name in a.maps:
        m = load_map(name)
        a._map = name
        env = gym.make('f110_gym:f110-v0', map=m['base'], map_ext='.png', num_agents=1,
                       timestep=0.01, lidar_dist=LIDAR_DIST)
        # gym 내장 TTC 충돌(속도 0으로 멈춤)은 끄고 차 외곽-맵 충돌로만 판정.
        # (TTC 판정은 벽에서 0.18m 떨어져 있어도 충돌로 잡는 경우가 있었음)
        for ag in env.sim.agents:
            ag.ttc_thresh = -1e9
        for run in range(a.runs):
            r = run_once(env, m, cfg, run, a)
            r = dict(tag=a.tag, map=name, run=run,
                     gap_minus_car=m['track'].gap_minus_car if m['track'] else '',
                     overrides=os.path.basename(a.overrides) if a.overrides else '',
                     set=' '.join(a.set), range_noise=a.range_noise,
                     dropout=a.dropout, delay=a.delay, **r)
            rows.append(r)
            print(f"{name} #{run}: {r['result']:9s} lap={r['lap1_time']!s:>7} "
                  f"clear={r['min_clearance']:.3f} steer_rate={r['steer_rate_mean']:.1f}deg/s "
                  f"{'col_s=' + str(r['col_s']) if r['col_s'] != '' else ''}", flush=True)
        env.close()
    with open(out_csv, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    print(f'\n== {a.tag} 요약 ==')
    for name in a.maps:
        rs = [r for r in rows if r['map'] == name]
        fin = [r for r in rs if r['finished']]
        laps = [r['lap1_time'] for r in fin]
        print(f"{name} (틈-차폭 {rs[0]['gap_minus_car']}): 완주 {len(fin)}/{len(rs)}"
              + (f", 랩 평균 {np.mean(laps):.2f}s (최고 {min(laps):.2f})" if laps else '')
              + f", 최소 여유 {min(r['min_clearance'] for r in rs):.3f}m")
    print(f'→ {out_csv}')


if __name__ == '__main__':
    main()
