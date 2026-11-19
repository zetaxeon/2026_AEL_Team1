"""gap_follow_node — 구간2 (덕트 통로 주행 + 장애물 회피)

입력 : /scan  (sensor_msgs/LaserScan)
출력 : /drive (ackermann_msgs/AckermannDriveStamped)
       → team1_launch.py 에서 /drive_lidar 로 리매핑 (mode_manager 가 /drive 로 넘김)
       → 시뮬 단독 시험(sim_gap_follow_launch.py)은 /drive 그대로

계산은 gap_follow.core (ROS 없는 순수 함수). 파라미터는 team1_bringup/config/params.yaml.
"""

import time
from dataclasses import asdict, fields

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from gap_follow.core import GapFollowConfig, compute_drive, limit_steer_rate


class GapFollow(Node):
    def __init__(self):
        super().__init__('gap_follow')
        defaults = asdict(GapFollowConfig())
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('drive_topic', '/drive')
        self.declare_parameter('timing_log_period', 2.0)   # [s] 콜백 처리시간 로그 주기

        cfg = {f.name: self.get_parameter(f.name).value for f in fields(GapFollowConfig)}
        self.cfg = GapFollowConfig.from_dict(cfg)
        self.log_period = float(self.get_parameter('timing_log_period').value)

        self.prev_steer = 0.0
        self.prev_stamp = None
        self.times_ms = []
        self.last_log = time.monotonic()
        self.n_stop = 0

        self.pub = self.create_publisher(
            AckermannDriveStamped, self.get_parameter('drive_topic').value, 10)
        self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value, self._on_scan,
            qos_profile_sensor_data)

        c = self.cfg
        self.get_logger().info(
            f'gap_follow 시작 | preprocess={c.use_preprocess} disparity={c.use_disparity} '
            f'speed_control={c.use_speed_control} steer_rate_limit={c.use_steer_rate_limit} '
            f'max_speed={c.max_speed:.2f}')

    def _on_scan(self, scan):
        t0 = time.perf_counter()
        c = self.cfg
        steer, speed, dbg = compute_drive(
            scan.ranges, scan.angle_min, scan.angle_increment, c,
            range_min=scan.range_min, range_max=scan.range_max)
        if not dbg['ok']:
            self.n_stop += 1

        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if c.use_steer_rate_limit:
            dt = 0.05 if self.prev_stamp is None else stamp - self.prev_stamp
            dt = float(np.clip(dt, 0.0, 0.2))     # 시간 역행/긴 끊김 방어
            steer = limit_steer_rate(self.prev_steer, steer,
                                     np.deg2rad(c.max_steer_rate_deg), dt)
        self.prev_stamp = stamp
        self.prev_steer = steer

        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.drive.steering_angle = float(steer)
        msg.drive.speed = float(speed)
        self.pub.publish(msg)

        self.times_ms.append((time.perf_counter() - t0) * 1e3)
        now = time.monotonic()
        if now - self.last_log >= self.log_period and self.times_ms:
            a = np.asarray(self.times_ms)
            self.get_logger().info(
                f'callback {a.size}회 mean={a.mean():.2f}ms p95={np.percentile(a, 95):.2f}ms '
                f'max={a.max():.2f}ms | stop={self.n_stop} valid={dbg["valid_ratio"]:.2f} '
                f'steer={np.rad2deg(steer):+.1f}° v={speed:.2f}')
            self.times_ms.clear()
            self.n_stop = 0
            self.last_log = now


def main(args=None):
    rclpy.init(args=args)
    node = GapFollow()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
