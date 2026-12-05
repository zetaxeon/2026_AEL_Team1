#!/usr/bin/env python3
"""수업 템플릿(ailab-hanyang/2026_lecture_ailab_wall_gap_follow, gap_follow/reactive_node.py, 빈칸 64곳)의
빈칸을 주석대로 채운 버전(아래 class T) vs core.compute_drive_baseline — 같은 스캔에서 조향·속도 비교.

  python3 sim_tools/check_baseline_template.py      # 시스템 python3. 영상 기록 pkl 이 있으면 시뮬 스캔도 씀
"""
import os
import pickle
import sys

import numpy as np
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO + '/gap_follow'); sys.path.insert(0, REPO + '/sim_tools')
from gap_follow.core import GapFollowConfig, compute_drive_baseline
import yaml

class T:  # 템플릿 값 그대로
    field_of_view = np.deg2rad(180.0); max_lidar_distance = 10.0; smoothing_window = 5
    bubble_radius = 0.45; max_steering_angle = np.deg2rad(24.0)
    straight_speed = 1.5; corner_speed = 1.0; sharp_corner_speed = 0.5
    front_slowdown_distance = 2.5; front_stop_distance = 0.7
    def preprocess_lidar(self, ranges):
        p = np.asarray(ranges, dtype=float).copy()
        p = np.nan_to_num(p, nan=0.0, posinf=self.max_lidar_distance, neginf=0.0)
        p = np.clip(p, 0.0, self.max_lidar_distance)
        if p.size >= self.smoothing_window:
            k = np.ones(self.smoothing_window, dtype=float) / self.smoothing_window
            p = np.convolve(p, k, mode='same')
        return p
    def find_max_gap(self, f):
        m = np.asarray(f) > 0.0
        if not np.any(m): return 0, 0
        pm = np.concatenate((np.array([False]), m, np.array([False])))
        t = np.diff(pm.astype(np.int8))
        s = np.flatnonzero(t == 1); e = np.flatnonzero(t == -1)
        j = int(np.argmax(e - s)); return int(s[j]), int(e[j])
    def find_best_point(self, a, b, r):
        if b <= a: return a
        g = np.asarray(r[a:b], dtype=float)
        if g.size == 0: return a
        return a + int(np.argmax(g))
    def determine_speed(self, front, steer):
        a = abs(steer)
        if front < self.front_stop_distance: return self.sharp_corner_speed
        if front < self.front_slowdown_distance or a > np.deg2rad(20.0): return self.sharp_corner_speed
        if a > np.deg2rad(10.0): return self.corner_speed
        return self.straight_speed
    def cb(self, ranges, amin, inc):
        n = len(ranges); amax = amin + (n - 1) * inc
        half = self.field_of_view / 2
        sa = max(float(amin), -half); ea = min(float(amax), half)
        si = int(np.ceil((sa - amin) / inc)); ei = int(np.floor((ea - amin) / inc)) + 1
        si = int(np.clip(si, 0, n)); ei = int(np.clip(ei, si, n))
        p = self.preprocess_lidar(ranges[si:ei])
        v = np.where(p > 0.0, p, np.inf)
        ci = int(np.argmin(v)); cd = float(v[ci])
        f = p.copy()
        if np.isfinite(cd):
            ba = np.arctan2(self.bubble_radius, max(cd, 1e-3))
            k = int(np.ceil(ba / inc))
            f[max(0, ci - k):min(f.size, ci + k + 1)] = 0.0
        g0, g1 = self.find_max_gap(f)
        b = self.find_best_point(g0, g1, f)
        st = float(np.clip(amin + (si + b) * inc, -self.max_steering_angle, self.max_steering_angle))
        fh = np.deg2rad(5.0)
        fs = int(np.clip(int(np.ceil((-fh - amin) / inc)), 0, n)); fe = int(np.clip(int(np.floor((fh - amin) / inc)) + 1, fs, n))
        fr = self.preprocess_lidar(ranges[fs:fe]); pf = fr[fr > 0.0]
        front = float(np.median(pf)) if pf.size else 0.0
        return st, float(self.determine_speed(front, st)), (g0, g1)

with open(REPO + '/team1_bringup/config/params.yaml') as fh:
    d = yaml.safe_load(fh)['gap_follow']['ros__parameters']
d.update(yaml.safe_load(open(REPO + '/team1_bringup/config/sim_baseline.yaml'))['gap_follow']['ros__parameters'])
cfg = GapFollowConfig.from_dict(d).validate()
t = T()
scans = []
pkl = REPO + '/sim_tools/results/video/compare_record.pkl'   # make_compare_video.py record
if os.path.exists(pkl):
    data = pickle.load(open(pkl, 'rb'))
    for key in [('A', 'baseline'), ('B', 'baseline'), ('A', 'safe'), ('B', 'safe')]:
        scans += [(r['scan'].astype(float), -4.7 / 2, 4.7 / 1079) for r in data[key]['rec']]
rng = np.random.default_rng(0)
for _ in range(3000):   # 무작위: 시뮬 270°/1080, TEA 360°/1515, 0·inf·nan 섞음
    if rng.random() < 0.5:
        n, amin, inc = 1080, -4.7 / 2, 4.7 / 1079
    else:
        n, amin, inc = 1515, -np.pi, 2 * np.pi / 1515
    r = rng.uniform(0.1, 12, n)
    r[rng.random(n) < 0.3] = 0.0; r[rng.random(n) < 0.05] = np.inf; r[rng.random(n) < 0.02] = np.nan
    scans.append((r, amin, inc))
mism = []
for i, (r, amin, inc) in enumerate(scans):
    a = t.cb(r, amin, inc)
    b = compute_drive_baseline(r, amin, inc, cfg)
    if not (np.isclose(a[0], b[0]) and np.isclose(a[1], b[1])):
        mism.append((i, a, b[:2], b[2].get('gap')))
print(f'스캔 {len(scans)}개 (시뮬 기록 {len(scans) - 3000} + 무작위 3000), 불일치 {len(mism)}')
for m in mism[:5]: print(m)
# 갭 없음 경우
z = np.zeros(1080)
print('전부 0 스캔: 템플릿', t.cb(z, -4.7/2, 4.7/1079)[:2], ' core', compute_drive_baseline(z, -4.7/2, 4.7/1079, cfg)[:2])
