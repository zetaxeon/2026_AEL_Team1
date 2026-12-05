#!/usr/bin/env python3
"""Gap follow 자동 평가 — ROS 없이 f1tenth_gym 을 직접 step 하며 DriveController 호출.

  python3 sim_tools/eval_gap_follow.py -n 10 --tag baseline --overrides team1_bringup/config/sim_baseline.yaml
  python3 sim_tools/eval_gap_follow.py -n 5 --laps 1 --tag safe --overrides team1_bringup/config/gap_safe.yaml \
      --set target_mode=balanced
  (시스템 파이썬, venv 끄고. f110_gym 이 ~/.local 에 있으므로 python3 -I 쓰면 안 됨)

파라미터: team1_bringup/config/params.yaml 의 gap_follow 섹션 → --overrides yaml → --set key=value 순으로 덮어씀.
결과: sim_tools/results/<tag>.csv (주행 1회 = 1행) + 콘솔 요약.

주행 1회 (미션, 공지 261119 기준: 3바퀴, 최대 5분):
  - 카메라 구간 안(맵 meta 의 start)에서 출발, 출발 자세 랜덤화 (seed = run 번호)
  - mode_manager.switch_logic 그대로 (params.yaml mode_manager): 좌우 ±90° 벽이 wall_dist_thresh 안에
    enter_count 스캔 연속 → LIDAR(gap follow), exit_count 스캔 연속 없음 → VISION
  - VISION 이고 카메라 구간 안이면 통로 중심선 pure pursuit (lane_follow 대용,
    lookahead/wheelbase = params.yaml lane_follow, 속도 --follow-speed)
  - VISION 인데 카메라 구간 밖이면 차선이 없으므로 gap follow 유지 + mode_drops 기록
  - 제어 --rate Hz (실차 LiDAR 20Hz), 물리 step --dt (기본 0.005 s. 0.01 은 질량 5 kg 모델에서 저속 발산)
  - 강건성 옵션: --range-noise σ[m], --dropout 비율(0으로 바꿈, --dropout-mode random|burst|grid|edge), --delay 제어 지연[s]
    edge: 모서리 먼 쪽 연속 누락 (실차 11/25 관찰 재현). --dropout = 모서리마다 구멍 확률, --dropout-burst = 평균 길이[점]
    --bg-dropout 비율 / --bg-burst 평균 길이: 벽면 짧은 구멍을 추가로 겹침. 실측 덕트 값 (sim_tools/corner_holes.py, 11/25 bag):
      모서리 구멍 확률 1.0, 길이 평균 13·90 % 22·최대 26 (시뮬 점) → --dropout 1.0 --dropout-mode edge --dropout-burst 13|16
      벽면 구멍 점 비율 0.15·평균 1.6 점 → --bg-dropout 0.15 --bg-burst 1.6
  - 상자별 최소 벽 거리 box1~3_clear: 상자 중심 ±0.6 m 진행 구간 (실측 맵 kind: poly 는 meta marks 순서: box, corner)
  - 지표: 전체 최소 벽 거리(min_clearance) + 전환 구간(전환 후 --transition-len m) 최소 벽 거리(trans_min_clearance).
    벽 거리는 맵 해상도(0.02 m) 단위로 계산됨
  - 종료: --laps 바퀴 / 충돌 / 트랙 이탈(통로 가장자리 + 0.25 m, 카메라 구간) / 역주행 / 3초 정지 / --timeout.
  - 모드 전환 좌우 거리는 0.15 m(TEA range_min) 미만을 버림 = 누락 점(0)을 벽으로 안 봄 (실차 노드와 같게). --section-only 면 첫 LiDAR 구간만
실차 차 모델 (12/3 bag 5개 /scan ICP 로 맞춤, docs/session_log.md 12/3):
  --steer-gain 1.23 1.23 --steer-bias -5.2 --plant-steer 17.1 24 --delay 0.1 --speed-gain 1.30
실측 통로 맵(make_track_maps.py --measured, meta kind: poly): box1/box2_clear = meta marks (track_c1203: 상자, 코너).
충돌 판정: 차 외곽(params.yaml vehicle: 뒷축→앞 car_front, 뒷축→뒤 car_rear, 폭 car_width) 샘플점이
맵 벽 픽셀에 닿으면 충돌 (gym 내장 TTC 판정은 끔). --car-front/--car-rear 로 덮어쓰기 가능.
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

from gap_follow.core import GapFollowConfig  # noqa: E402
from gap_follow.corner_entry import DriveController  # noqa: E402
from track import Box, PolyTrack, Track  # noqa: E402

sys.path.insert(0, os.path.join(REPO, 'mode_manager'))
from mode_manager.switch_logic import LIDAR, VISION, SectionSwitcher, sector_min  # noqa: E402

MAPS = os.path.join(REPO, 'team1_bringup', 'maps')
PARAMS = os.path.join(REPO, 'team1_bringup', 'config', 'params.yaml')
SCAN_FOV, SCAN_N = 4.7, 1080          # f1tenth_gym 기본 LiDAR
LIDAR_DIST = 0.29                     # [m] 뒷축→LiDAR (실측 11/19. f1tenth_gym 기본 0.275, lidar_dist = LiDAR-뒷축 거리)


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
    return GapFollowConfig.from_dict(d).validate()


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
        if m.get('kind') == 'poly':      # 실측 통로 맵 (make_track_maps.py --measured)
            track = PolyTrack.load_geometry(os.path.join(os.path.dirname(base), m['geometry']),
                                            wall_t=m['wall_t'], room_margin=m['room_margin'],
                                            width=m['width'],
                                            marks=[(k['name'], k['s']) for k in m.get('marks') or []])
        else:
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

def load_vehicle_params():
    """params.yaml 의 vehicle 섹션 (차 외곽, 뒷축 기준). 차 위치(f1tenth_gym pose) = 뒷축."""
    with open(PARAMS) as f:
        v = yaml.safe_load(f)['vehicle']['ros__parameters']
    return float(v['car_front']), float(v['car_rear']), float(v['car_width'])


def make_footprint(front, rear, width, step=0.07):
    """차 외곽 샘플점 (뒷축 원점, +x 앞). 앞 front, 뒤 rear, 폭 width. 변마다 step 이하 간격."""
    nx = max(2, int(np.ceil((front + rear) / step)) + 1)
    ny = max(2, int(np.ceil(width / step)) + 1)
    xs = np.linspace(-rear, front, nx)
    ys = np.linspace(-width / 2, width / 2, ny)
    edge = [np.c_[xs, np.full(nx, ys[0])], np.c_[xs, np.full(nx, ys[-1])],
            np.c_[np.full(ny, xs[0]), ys], np.c_[np.full(ny, xs[-1]), ys]]
    return np.unique(np.vstack(edge), axis=0)


def set_vehicle(front, rear, width):
    """충돌 외곽·상자 구간 기준을 바꿈 (main 의 --car-front/--car-rear 용)."""
    global CAR_FRONT, CAR_REAR, CAR_W, FOOT, FOOT_X, BOX_WINDOW
    CAR_FRONT, CAR_REAR, CAR_W = front, rear, width
    FOOT = make_footprint(front, rear, width)
    FOOT_X = (front - rear) / 2              # 차체 중앙 = 뒷축에서 앞으로
    BOX_WINDOW = 0.2 + (front + rear) / 2 + 0.1   # 상자 반 길이 + 차 반 길이 + 여유


set_vehicle(*load_vehicle_params())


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


SCAN_RANGE_MIN = 0.15   # 실차 TEA 드라이버 range_min. mode_manager_node 는 scan.range_min 미만(누락 점 0 포함)을 버림


def wall_sides(scan, ang_min, ang_inc, mm):
    """mode_manager_node 와 같은 방식: 좌/우 섹터 최소 거리 (range_min 미만·0 은 무시)."""
    kw = dict(range_min=SCAN_RANGE_MIN, range_max=30.0)
    left = sector_min(scan, ang_min, ang_inc, mm['left_angle_deg'], mm['sector_half_width_deg'], **kw)
    right = sector_min(scan, ang_min, ang_inc, mm['right_angle_deg'], mm['sector_half_width_deg'], **kw)
    return left, right


OFF_TRACK_MARGIN = 0.25   # [m] 차 중심이 통로 가장자리에서 이만큼 벗어나면 트랙 이탈
# 상자별 최소 벽 거리: 차체 중앙(뒷축 + FOOT_X)이 상자 중심 ± BOX_WINDOW 일 때 (set_vehicle 에서 계산)


EDGE_JUMP = 0.3   # [m] edge 모드: 이웃 거리 차가 이보다 크면 모서리 (깨끗한 시뮬 스캔 기준)


def edge_dropout_mask(rng, scan, prob, mean_len, jump=EDGE_JUMP):
    """edge 모드: 모서리(이웃 거리 차 > jump)마다 확률 prob 로 먼 쪽 빔 L 개를 0 으로.
    L ~ 균등[0.5·mean_len, 1.5·mean_len] (스캔마다 달라짐 = 깜빡임). 실차 11/25 관찰: 상자 모서리 옆·먼 벽 경계가 연속 누락."""
    r = np.asarray(scan, dtype=float)
    n = r.size
    mask = np.zeros(n, bool)
    k = np.flatnonzero(np.abs(np.diff(r)) > jump)
    lo, hi = max(1, int(round(0.5 * mean_len))), max(1, int(round(1.5 * mean_len)))
    for c in k:
        if rng.random() >= prob:
            continue
        L = int(rng.integers(lo, hi + 1))
        if r[c + 1] > r[c]:             # c+1 쪽이 멀다 → c+1 부터 위로
            mask[c + 1:min(n, c + 1 + L)] = True
        else:                           # c 쪽이 멀다 → c 부터 아래로
            mask[max(0, c + 1 - L):c + 1] = True
    return mask


def dropout_mask(rng, n, frac, mode='random', burst=5.0, scan=None):
    """누락 점(→ 0) 마스크. 실측 TEA 패턴(구멍 길이 분포)은 bag 확보 후 sim_tools/scan_holes.py 로 확인해서 고를 것.
    random: 점마다 독립 frac / burst: 길이 ~ 기하분포(평균 burst) 인 구멍을 비율 frac 이 되도록 /
    grid: 주기 round(1/frac) 마다 같은 인덱스(매 스캔 같은 각도가 빠짐) /
    edge: 모서리 먼 쪽 연속 누락 (frac = 모서리마다 구멍 확률, burst = 평균 길이 [점]), scan 필요."""
    if mode == 'edge':
        return edge_dropout_mask(rng, scan, frac, burst)
    if mode == 'random':
        return rng.random(n) < frac
    mask = np.zeros(n, bool)
    if mode == 'grid':
        if frac >= 1.0:
            mask[:] = True
            return mask
        period = 1.0 / frac
        mask[np.round(np.arange(0, n, period)).astype(int).clip(0, n - 1)] = True
        return mask
    # burst: 길이 ~ 기하분포(평균 burst) 구멍을 무작위 위치에 비율 frac 에 닿을 때까지 추가
    target = int(round(frac * n))
    p = 1.0 / max(burst, 1.0)
    while mask.sum() < target:
        s0 = int(rng.integers(0, n))
        mask[s0:s0 + int(rng.geometric(p))] = True
    return mask


COMPLETION_POINTS = {3: 20, 2: 15, 1: 10, 0: 5}     # 공지: 3바퀴 20, 2바퀴 15, 1바퀴 10, 0바퀴 5


def run_once(env, m, cfg, run, a, record=None):
    """주행 1회. 기본 = 미션(공지 기준): 카메라 구간 안에서 출발해 --laps 바퀴, 제한 --timeout 초.

    mode_manager.switch_logic 으로 VISION/LIDAR 전환:
      VISION + 카메라 구간 안 → 중심선 pure pursuit (lane_follow 대용)
      LIDAR                  → gap follow
      VISION + 카메라 구간 밖 → 차선이 없으므로 gap follow 유지, mode_drops 로 기록
    --section-only: 첫 LiDAR 구간만 (전환 후 다음 카메라 구간 도착 = 완주). 튜닝용으로 빠름.
    """
    rng = np.random.default_rng(run)
    tr = m['track']
    if tr is None or not tr.break_s:
        raise SystemExit('트랙 meta(카메라 구간 정보)가 있는 맵만 지원')
    P = tr.perimeter
    b0, b1 = tr.break_s

    def in_camera(sv):
        return b0 <= sv <= b1

    s0 = (tr.start['s'] if a.start_s is None else a.start_s) + rng.uniform(-0.3, 0.3)
    off0 = rng.uniform(-0.1, 0.1) * tr.width
    sx, sy, syaw = tr.to_world(s0, off0)
    syaw += np.deg2rad(rng.uniform(-5, 5))
    obs, _, done, _ = env.reset(np.array([[sx, sy, syaw]]))
    section_goal = (b0 - s0) % P          # 다음 카메라 구간 시작까지

    ang_inc = SCAN_FOV / (SCAN_N - 1)
    ang_min = -SCAN_FOV / 2
    dt = a.dt
    ctrl_every = max(1, int(round(1.0 / (a.rate * dt))))
    delay_steps = int(round(a.delay / dt))
    cmd_queue = deque()                 # (적용 시각 step, steer, speed)
    steer_cmd, speed_cmd = 0.0, 0.0
    prev_steer = 0.0
    controller = DriveController()
    steers, cb_ms = [], []
    trace = []
    min_clear = np.inf
    max_steer = np.deg2rad(cfg.max_steering_angle_deg)

    mm = a.mm
    sw = SectionSwitcher(wall_dist_thresh=mm['wall_dist_thresh'], enter_count=mm['enter_count'],
                         exit_count=mm['exit_count'], allow_return=mm['allow_return'],
                         initial=VISION)
    handovers = []                      # LiDAR 전환 s
    trans_until = -np.inf               # 전환 구간 = 전환 시점부터 --transition-len [m] 진행할 때까지
    trans_clear = np.inf
    n_drop, drop_s = 0, ''
    min_clear_s = np.nan
    box_s = [b.s for b in tr.boxes] or [ms for _, ms in getattr(tr, 'marks', [])]   # poly 맵: marks
    box_clear = [np.inf] * len(box_s)     # 상자별 (상자 중심 ±BOX_WINDOW 진행 구간) 최소 벽 거리
    use_gap = False
    lidar_time = 0.0
    first_lidar_prog = None

    progress = 0.0
    s_prev = float(tr.to_track(sx, sy)[0])
    s_now = s_prev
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
            if a.dropout > 0 or a.bg_dropout > 0:
                drop = np.zeros(scan.size, bool)
                if a.dropout > 0:
                    drop |= dropout_mask(rng, scan.size, a.dropout, a.dropout_mode, a.dropout_burst,
                                         scan=scan)
                if a.bg_dropout > 0:        # 벽면 짧은 구멍 (edge 와 함께 쓰는 용도)
                    drop |= dropout_mask(rng, scan.size, a.bg_dropout, 'burst', a.bg_burst)
                scan[drop] = 0.0
            prev_mode = sw.mode
            mode = sw.update(*wall_sides(scan, ang_min, ang_inc, mm))
            if prev_mode == VISION and mode == LIDAR:
                handovers.append(round(s_now, 2))
                trans_until = progress + a.transition_len
                if first_lidar_prog is None:
                    first_lidar_prog = progress
            if prev_mode == LIDAR and mode == VISION and not in_camera(s_now):
                n_drop += 1                 # LiDAR 구간 안에서 벽을 놓침
                if drop_s == '':
                    drop_s = round(s_now, 2)
            use_gap = mode == LIDAR or not in_camera(s_now)
            dbg = None
            if use_gap:
                t0 = time.perf_counter()
                st, sp, dbg = controller.compute(scan, ang_min, ang_inc, cfg,
                                                  dt=ctrl_every * dt, range_min=0.0, range_max=30.0)
                cb_ms.append((time.perf_counter() - t0) * 1e3)
                steers.append(st)
            else:
                controller.reset()
                st = centerline_follow(tr, x, y, yaw, a.follow_lookahead, a.wheelbase, max_steer)
                sp = a.follow_speed
            prev_steer = st
            cmd_queue.append((k + delay_steps, st, sp))
            if record is not None:          # 영상용 (sim_tools/make_compare_video.py)
                record.append(dict(t=k * dt, x=x, y=y, yaw=yaw, v=float(obs['linear_vels_x'][0]),
                                   s=s_now, mode=mode, use_gap=use_gap, steer=st, speed=sp,
                                   scan=scan.astype(np.float32),
                                   alpha=dbg.get('alpha') if dbg else None,
                                   tdist=dbg.get('target_dist') if dbg else None,
                                   fallback=bool(dbg.get('fallback')) if dbg else False))
        while cmd_queue and cmd_queue[0][0] <= k:
            _, steer_cmd, speed_cmd = cmd_queue.popleft()

        # 실제 바퀴 각 (steer_cmd 는 다음 step 에도 쓰이므로 덮어쓰지 않음)
        wheel = steer_cmd
        if a.steer_gain:                    # 명령 → 실제 바퀴 각 비율 (+ = 왼쪽). 1 보다 크면 과조향
            wheel = wheel * (a.steer_gain[0] if wheel > 0 else a.steer_gain[1])
        if a.steer_bias:                    # 바퀴 중립 오프셋 (+ = 왼쪽). 12/3 bag: 약 -4.8° (오른쪽)
            wheel = wheel + np.deg2rad(a.steer_bias)
        if a.plant_steer:                   # 실제 바퀴 한계 (명령과 별개, + = 왼쪽)
            wheel = float(np.clip(wheel, -np.deg2rad(a.plant_steer[1]), np.deg2rad(a.plant_steer[0])))
        obs, _, done, _ = env.step(np.array([[wheel, speed_cmd * a.speed_gain]]))   # --speed-gain: 실제/명령 속도
        x, y, yaw = obs['poses_x'][0], obs['poses_y'][0], obs['poses_theta'][0]
        t = (k + 1) * dt
        if use_gap:
            lidar_time += dt
        clr = footprint_clearance(m, x, y, yaw)
        if clr < min_clear:
            min_clear, min_clear_s = clr, s_now
        for j, bs in enumerate(box_s):
            if abs((s_now + FOOT_X - bs + P / 2) % P - P / 2) <= BOX_WINDOW:   # 차체 중앙 기준
                box_clear[j] = min(box_clear[j], clr)
        if progress <= trans_until:
            trans_clear = min(trans_clear, clr)
        if a.trace and k % 5 == 0:
            trace.append((t, x, y, yaw, obs['linear_vels_x'][0], steer_cmd, speed_cmd, int(use_gap),
                          controller.phase, controller.direction,
                          dbg.get('front', np.nan) if dbg else np.nan,
                          dbg.get('alpha', np.nan) if dbg else np.nan))

        if footprint_hit(m, x, y, yaw):
            result = 'collision'
            col_xy = (x, y)
            col_s = float(tr.to_track(x, y)[0])
            break

        s_now, off_now = (float(v) for v in tr.to_track(x, y))
        if in_camera(s_now) and abs(off_now) > tr.width / 2 + OFF_TRACK_MARGIN:
            # 카메라 구간(벽 없음)으로 트랙을 벗어남. 진행 거리만 보면 바깥을 돌아도 바퀴가 세어지므로 실패 처리
            result = 'off_track'
            col_xy = (x, y)
            col_s = s_now
            break
        ds = (s_now - s_prev + P / 2) % P - P / 2       # 둘레 경계 넘는 것 처리
        progress += ds
        s_prev = s_now
        if progress < -1.0:
            result = 'reverse'
            break
        if progress >= (len(lap_marks) + 1) * P:
            lap_marks.append(t)
        if a.section_only and first_lidar_prog is not None and progress >= section_goal:
            result = 'finish'
            break
        if not a.section_only and len(lap_marks) >= a.laps:
            result = 'finish'
            break
        stall_t = stall_t + dt if abs(obs['linear_vels_x'][0]) < 0.05 else 0.0
        if stall_t > 3.0:
            result = 'stall'
            break

    if a.trace:
        trace.append((t, x, y, yaw, obs['linear_vels_x'][0], steer_cmd, speed_cmd, int(use_gap),
                      controller.phase, controller.direction,
                      dbg.get('front', np.nan) if dbg else np.nan,
                      dbg.get('alpha', np.nan) if dbg else np.nan))
        with open(os.path.join(a.out, f'{a.tag}_{a._map}_{run}_trace.csv'), 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(('t', 'x', 'y', 'yaw', 'v', 'steer_cmd', 'speed_cmd', 'lidar',
                             'corner_phase', 'corner_direction', 'front', 'target_alpha'))
            writer.writerows(trace)
    laps = len(lap_marks)
    lap_times = np.diff([0.0] + lap_marks).tolist()
    st = np.asarray(steers)
    dsteer = np.abs(np.diff(st)) if st.size > 1 else np.zeros(1)
    lidar_prog = progress - first_lidar_prog if first_lidar_prog is not None else 0.0
    row = dict(
        result=result, finished=int(result == 'finish'), laps_done=laps,
        completion_pts=COMPLETION_POINTS[min(laps, 3)] if not a.section_only else '',
        total_time=round(lap_marks[-1], 2) if laps else '',
        lap1_time=round(lap_times[0], 2) if laps > 0 else '',
        lap2_time=round(lap_times[1], 2) if laps > 1 else '',
        lap3_time=round(lap_times[2], 2) if laps > 2 else '',
        best_lap=round(min(lap_times), 2) if laps else '',
        sim_time=round(t, 2), progress_m=round(progress, 2),
        lidar_time=round(lidar_time, 2),
        handover_s=handovers[0] if handovers else '', n_handover=len(handovers),
        lidar_progress_m=round(lidar_prog, 2),
        mode_drops=n_drop, first_drop_s=drop_s,
        col_x=round(col_xy[0], 3) if result in ('collision', 'off_track') else '',
        col_y=round(col_xy[1], 3) if result in ('collision', 'off_track') else '',
        col_s=round(col_s, 2) if result in ('collision', 'off_track') else '',
        col_in_lidar=int(use_gap) if result in ('collision', 'off_track') else '',
        min_clearance=round(min_clear, 3),
        min_clear_s=round(min_clear_s, 2) if np.isfinite(min_clear_s) else '',   # 최소 벽 거리가 나온 진행 위치 s
        trans_min_clearance=round(trans_clear, 3) if np.isfinite(trans_clear) else '',
        **{f'box{j + 1}_clear': (round(c, 3) if np.isfinite(c) else '') for j, c in enumerate(box_clear)},
        steer_rate_mean=round(float(np.rad2deg(dsteer.mean()) * a.rate), 2),   # [deg/s] gap follow 중
        steer_step_max=round(float(np.rad2deg(dsteer.max())), 2),              # [deg/주기]
        cb_ms_mean=round(float(np.mean(cb_ms)), 3) if cb_ms else '',
        start_x=round(sx, 3), start_y=round(sy, 3), start_yaw=round(syaw, 3))
    return row


# ───────────────────────── main ─────────────────────────

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--maps', nargs='+',
                    default=['track_w0.8_b0.4', 'track_w1.0_b0.4', 'track_w1.2_b0.4'],
                    help='기본 = 막는 비율 0.4 (기본 시험). b0.5 는 한계 시험')
    ap.add_argument('-n', '--runs', type=int, default=10)
    ap.add_argument('--laps', type=int, default=3, help='미션 바퀴 수 (공지: 3바퀴)')
    ap.add_argument('--section-only', action='store_true',
                    help='첫 LiDAR 구간만 평가 (전환 → 다음 카메라 구간 도착 = 완주). 튜닝용')
    ap.add_argument('--timeout', type=float, default=300.0,
                    help='[s] 주행 1회 최대 시뮬 시간 (공지: 3바퀴 최대 5분)')
    ap.add_argument('--rate', type=float, default=20.0, help='[Hz] 제어 주기 (실차 LiDAR 20Hz)')
    ap.add_argument('--dt', type=float, default=0.005,
                    help='[s] 물리 step. 0.005 기본: 하드웨어 팀 모터 모델(m 5 kg, I 그대로)은 0.01 에서 '
                         '0.50~0.55 m/s 일 때 RK4 발산 (11/27)')
    ap.add_argument('--range-noise', type=float, default=0.0, help='[m] 거리 노이즈 표준편차')
    ap.add_argument('--dropout', type=float, default=0.0, help='점 누락 비율 (0으로 바꿈)')
    ap.add_argument('--dropout-mode', default='random', choices=['random', 'burst', 'grid', 'edge'],
                    help='누락 패턴: random 점마다 독립 / burst 연속 구간 묶음(평균 길이 --dropout-burst) / '
                         'grid 일정 간격(매 스캔 같은 인덱스)')
    ap.add_argument('--dropout-burst', type=float, default=5.0, help='burst 모드 평균 구멍 길이 [점]')
    ap.add_argument('--bg-dropout', type=float, default=0.0,
                    help='추가 벽면 누락 비율 (burst, --dropout-mode 와 별도로 겹침). 실측 덕트 0.15 (corner_holes.py)')
    ap.add_argument('--bg-burst', type=float, default=1.6, help='--bg-dropout 평균 구멍 길이 [점] (실측 덕트 1.6)')
    ap.add_argument('--delay', type=float, default=0.0, help='[s] 제어 지연')
    ap.add_argument('--overrides', default=None)
    ap.add_argument('--set', nargs='*', default=[], metavar='KEY=VAL')
    ap.add_argument('--transition-len', type=float, default=3.0,
                    help='[m] 카메라→LiDAR 전환 후 이 거리까지를 전환 구간으로 보고 최소 벽 거리 따로 기록')
    ap.add_argument('--car-front', type=float, default=None,
                    help='[m] 뒷축→앞 범퍼 (기본 params.yaml vehicle.car_front)')
    ap.add_argument('--car-rear', type=float, default=None,
                    help='[m] 뒷축→뒤 범퍼 (기본 params.yaml vehicle.car_rear)')
    ap.add_argument('--start-s', type=float, default=None,
                    help='[m] 출발 진행 위치 s (기본 = 맵 meta start, 카메라 구간 안). 예: 12.5 = 상자 구간 직전 LiDAR 통로')
    ap.add_argument('--plant-steer', type=float, nargs=2, default=None, metavar=('LEFT', 'RIGHT'),
                    help='[deg] 차가 실제로 꺾을 수 있는 바퀴 각 왼쪽·오른쪽 (명령은 그대로, 시뮬 차에서만 자름). '
                         '예: 13.2 19.8. 기본 = 제한 없음(gym s_max 24°)')
    ap.add_argument('--speed-gain', type=float, default=1.0,
                    help='실제 속도 / 명령 속도 (시뮬 차에서만 곱함). 12/3 bag ICP: 1.30 (명령 0.6 → 실제 0.78 m/s)')
    ap.add_argument('--steer-bias', type=float, default=0.0, metavar='DEG',
                    help='[deg] 실제 바퀴 = 명령 × --steer-gain + 이 값 (+ = 왼쪽), 그다음 --plant-steer 로 자름. '
                         '12/3 bag(notch_v05·v06) /scan ICP 로 맞춘 값: --steer-gain 1.23 1.23 --steer-bias -5.2 '
                         '--plant-steer 17.1 24 --delay 0.1 --speed-gain 1.30')
    ap.add_argument('--steer-gain', type=float, nargs=2, default=None, metavar=('LEFT', 'RIGHT'),
                    help='실제 바퀴 각 / 명령 각 (왼쪽·오른쪽). --plant-steer 보다 먼저 적용. '
                         '예: 1.45 1.14 (조원 11/25 영상: 서보 끝 명령 13.8°/19.3° 에 바퀴 20°/22°)')
    ap.add_argument('--follow-speed', type=float, default=1.0, help='[m/s] 중심선 추종 속도')
    ap.add_argument('--tag', default='run')
    ap.add_argument('--trace', action='store_true', help='주행마다 궤적 csv 저장 (그림용)')
    ap.add_argument('--out', default=os.path.join(HERE, 'results'))
    a = ap.parse_args()

    import gym  # f110_gym 등록 (시스템 파이썬)
    cfg = load_config(a.overrides, a.set)
    f0, r0, w0 = load_vehicle_params()
    set_vehicle(a.car_front if a.car_front is not None else f0,
                a.car_rear if a.car_rear is not None else r0, w0)
    print(f'차 외곽 (뒷축 기준): 앞 {CAR_FRONT:.3f} / 뒤 {CAR_REAR:.3f} / 폭 {CAR_W:.3f} m')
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
                       timestep=a.dt, lidar_dist=LIDAR_DIST)
        env = env.unwrapped  # gym OrderEnforcing.reset does not accept positional poses
        if a.plant_steer:
            plant_params = dict(env.params)
            plant_params.update(s_min=-np.deg2rad(a.plant_steer[1]),
                                s_max=np.deg2rad(a.plant_steer[0]))
            env.update_params(plant_params)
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
                     car_front=CAR_FRONT, car_rear=CAR_REAR,
                     dropout=a.dropout, dropout_mode=a.dropout_mode if a.dropout else '',
                     dropout_burst=a.dropout_burst if a.dropout else '', bg_dropout=a.bg_dropout,
                     dt=a.dt, delay=a.delay,
                     plant_steer='/'.join(f'{v:g}' for v in a.plant_steer) if a.plant_steer else '',
                     steer_gain='/'.join(f'{v:g}' for v in a.steer_gain) if a.steer_gain else '',
                     steer_bias=a.steer_bias, speed_gain=a.speed_gain, **r)
            rows.append(r)
            print(f"{name} #{run}: {r['result']:9s} lap={r['lap1_time']!s:>7} "
                  f"clear={r['min_clearance']:.3f} steer_rate={r['steer_rate_mean']:.1f}deg/s "
                  f"{'col_s=' + str(r['col_s']) if r['col_s'] != '' else ''}", flush=True)
        env.close()
    with open(out_csv, 'w', newline='') as f:
        keys = list(dict.fromkeys(k for r in rows for k in r))   # 맵마다 box 열 수가 다를 수 있음 (poly 맵 marks)
        w = csv.DictWriter(f, fieldnames=keys, restval='')
        w.writeheader()
        w.writerows(rows)

    print(f'\n== {a.tag} 요약 ==')
    for name in a.maps:
        rs = [r for r in rows if r['map'] == name]
        laps = [r['laps_done'] for r in rs]
        fin = [r for r in rs if r['finished']]
        line = f"{name} (틈-차폭 {rs[0]['gap_minus_car']}): 완주 {len(fin)}/{len(rs)}"
        if not a.section_only:
            line += (f", 바퀴 평균 {np.mean(laps):.1f}, 완주점수 평균 "
                     f"{np.mean([r['completion_pts'] for r in rs]):.1f}")
            tt = [r['total_time'] for r in fin]
            if tt:
                line += f", 3바퀴 시간 평균 {np.mean(tt):.1f}s"
        else:
            lt = [r['sim_time'] for r in fin]
            if lt:
                line += f", 구간 시간 평균 {np.mean(lt):.1f}s"
        tc = [r['trans_min_clearance'] for r in rs if r['trans_min_clearance'] != '']
        print(line + f", 최소 여유 {min(r['min_clearance'] for r in rs):.3f}m"
              + (f", 전환구간 최소 {min(tc):.3f}m" if tc else ''))
    print(f'→ {out_csv}')


if __name__ == '__main__':
    main()
