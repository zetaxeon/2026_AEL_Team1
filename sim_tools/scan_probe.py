#!/usr/bin/env python3
"""실차 LiDAR 방향·상태 확인: 1초마다 /scan 의 주기, 점 수, 각도 범위, frame_id, 유효 점 비율,
0°(정면) / +90°(왼쪽) / -90°(오른쪽) / 180°(뒤) 방향 거리(±2° 안 유효값 중간값)를 출력.

  source /opt/ros/humble/setup.bash
  python3 ~/f1tenth_ws/src/2026_AEL_Team1/sim_tools/scan_probe.py [--topic /scan]

정면에 손/상자를 대면 '정면' 값만, 왼쪽에 대면 '+90(왼)' 값만 작아져야 함 (docs/car_day_checklist.md 2단계).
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
    def __init__(self, topic):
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
        print(f'{hz:5.1f} Hz  {r.size}점  {math.degrees(m.angle_min):+.0f}~{math.degrees(m.angle_max):+.0f}° '
              f'(Δ{math.degrees(m.angle_increment):.3f}°)  frame={m.header.frame_id}  유효 {ok.mean():.2f}  | '
              f'정면 {at(0)}  +90(왼) {at(90)}  -90(오) {at(-90)}  뒤 {at(180)} m', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/scan')
    a = ap.parse_args()
    rclpy.init()
    n = Probe(a.topic)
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
