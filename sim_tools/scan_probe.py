#!/usr/bin/env python3
"""실차 LiDAR 방향·상태 확인: 1초마다 /scan 의 주기, 점 수, 각도 범위, frame_id, 유효 점 비율,
0°(정면) / +90°(왼쪽) / -90°(오른쪽) / 180°(뒤) 방향 거리(±2° 안 유효값 중간값)를 출력.

  source /opt/ros/humble/setup.bash
  python3 ~/f1tenth_ws/src/2026_AEL_Team1/sim_tools/scan_probe.py [--topic /scan]

정면에 손/상자를 대면 '정면' 값만, 왼쪽에 대면 '+90(왼)' 값만 작아져야 함 (docs/car_day_checklist.md 2단계).

차체 점 확인: 주변 --near[m] 안에 아무것도 없게 두고 보면, 그래도 잡히는 각도 구간 = 차 부품(Jetson·안테나·케이지).
  '가까운 점' 에 ±135° 안 구간이 나오면 gap_follow·mode_manager 가 그 점을 씀 → 부품 위치 조정 또는 scan_half_fov_deg 확인.
"""

import argparse
import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Probe(Node):
    def __init__(self, topic, near=0.35, fov=135.0):
        self.near, self.fov = near, fov
        super().__init__('scan_probe')
        self.create_subscription(LaserScan, topic, self.cb, qos_profile_sensor_data)
        self.stamps, self.last = [], None
        self.create_timer(1.0, self.report)

    def cb(self, m):
        self.stamps.append(time.monotonic())
        self.last = m

    def report(self):
        m = self.last
        if m is None:
            print('… /scan 기다리는 중')
            return
        now = time.monotonic()
        self.stamps = [t for t in self.stamps if now - t <= 2.0]
        hz = (len(self.stamps) - 1) / (self.stamps[-1] - self.stamps[0]) if len(self.stamps) > 1 else 0.0
        r = np.asarray(m.ranges, float)
        ang = m.angle_min + m.angle_increment * np.arange(r.size)
        with np.errstate(invalid='ignore'):
            ok = np.isfinite(r) & (r >= max(m.range_min, 0.15)) & (r <= m.range_max)

        def at(deg):
            d = np.angle(np.exp(1j * (ang - math.radians(deg))))
            sel = ok & (np.abs(d) <= math.radians(2.0))
            return f'{np.median(r[sel]):5.2f}' if sel.any() else '  -- '
        close = ok & (r < self.near)
        segs = []
        if close.any():
            idx = np.flatnonzero(close)
            groups = np.split(idx, np.flatnonzero(np.diff(idx) > 5) + 1)   # 무효 점(0) 몇 개로 끊긴 건 한 구간으로
            for g in groups:
                a0, a1 = math.degrees(ang[g[0]]), math.degrees(ang[g[-1]])
                inside = min(abs(a0), abs(a1)) <= self.fov
                segs.append(f"{a0:+.0f}~{a1:+.0f}°({np.min(r[g]):.2f}m{', ±%d° 안!' % self.fov if inside else ''})")
        near_txt = ' '.join(segs[:8]) if segs else '없음'
        print(f'{hz:5.1f} Hz  {r.size}점  {math.degrees(m.angle_min):+.0f}~{math.degrees(m.angle_max):+.0f}° '
              f'(Δ{math.degrees(m.angle_increment):.3f}°)  frame={m.header.frame_id}  유효 {ok.mean():.2f}  | '
              f'정면 {at(0)}  +90(왼) {at(90)}  -90(오) {at(-90)}  뒤 {at(180)} m  | {self.near:.2f} m 안 점: {near_txt}', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/scan')
    ap.add_argument('--near', type=float, default=0.35, help='[m] 이보다 가까운 점이 잡히는 각도 구간 출력 (차체 점 확인)')
    ap.add_argument('--fov', type=float, default=135.0, help='±[deg] gap_follow·mode_manager 가 쓰는 범위 (scan_half_fov_deg)')
    a = ap.parse_args()
    rclpy.init()
    n = Probe(a.topic, a.near, a.fov)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
