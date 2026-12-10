"""gap_follow_node — 구간2 (덕트 통로 주행 + 장애물 회피)

입력 : /scan  (sensor_msgs/LaserScan)
출력 : /drive (ackermann_msgs/AckermannDriveStamped)
       → team1_launch.py 에서 /drive_lidar 로 리매핑 (mode_manager 가 /drive 로 넘김)
       → 시뮬 단독 시험(sim_gap_follow_launch.py 등)은 /drive 그대로

계산은 gap_follow.core (ROS 없는 순수 함수). 파라미터는 team1_bringup/config/params.yaml (+ 프리셋).
모든 GapFollowConfig 필드는 실행 중 `ros2 param set /gap_follow <이름> <값>` / rqt_reconfigure 로 변경 가능.

debug:=true 일 때만 발행
  /gap/scan_pre     1~4단계 후 LaserScan (NaN → 0, safety ROI 에 맞춰 angle_min 조정)
  /gap/scan_ext     5단계 후 LaserScan
  /gap/breakpoints  모서리 위치 MarkerArray (구)
  /gap/target       목표 방향 Marker (화살표)
"""

import time
from dataclasses import asdict, fields

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

from gap_follow.core import GapFollowConfig, compute_drive, limit_steer_rate

CFG_NAMES = {f.name for f in fields(GapFollowConfig)}


class GapFollow(Node):
    def __init__(self):
        super().__init__('gap_follow')
        for name, value in asdict(GapFollowConfig()).items():
            self.declare_parameter(name, value)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('drive_topic', '/drive')
        self.declare_parameter('timing_log_period', 2.0)   # [s] 콜백 처리시간 로그 주기
        self.declare_parameter('debug', False)             # /gap/* 디버그 토픽 발행

        cfg = {n: self.get_parameter(n).value for n in CFG_NAMES}
        self.cfg = GapFollowConfig.from_dict(cfg).validate()
        self.log_period = float(self.get_parameter('timing_log_period').value)
        self.debug = bool(self.get_parameter('debug').value)
        self.add_on_set_parameters_callback(self._on_set_params)

        self.prev_steer = 0.0
        self.prev_alpha = None
        self.prev_speed = 0.0
        self.odom_speed = 0.0
        self.odom_seen = False
        self.prev_stamp = None
        self.times_ms = []
        self.last_log = time.monotonic()
        self.n_stop = 0

        self.pub = self.create_publisher(
            AckermannDriveStamped, self.get_parameter('drive_topic').value, 10)
        self.pub_pre = self.create_publisher(LaserScan, '/gap/scan_pre', 5)
        self.pub_ext = self.create_publisher(LaserScan, '/gap/scan_ext', 5)
        self.pub_bp = self.create_publisher(MarkerArray, '/gap/breakpoints', 5)
        self.pub_target = self.create_publisher(Marker, '/gap/target', 5)
        self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value, self._on_scan,
            qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self._log_cfg('gap_follow 시작')

    # ── 파라미터 ──
    def _log_cfg(self, head):
        c = self.cfg
        if c.algorithm == 'baseline':
            body = 'algorithm=baseline (수업 흐름 재구현 기준선, 토글 무시)'
        else:
            body = (f'algorithm=improved preprocess={c.use_preprocess} disparity={c.use_disparity}'
                    f'({c.disparity_mode},{c.bp_ref},hw={c.half_width}) pp={c.use_pp_steer} '
                    f'rate={c.use_steer_rate_limit} speed={c.use_speed_control} '
                    f'target={c.target_mode} gap_thr={c.gap_threshold} front_block={c.use_front_block}')
        self.get_logger().info(f'{head} | {body} max_speed={c.max_speed:.2f} debug={self.debug}')

    def _on_set_params(self, params):
        d = asdict(self.cfg)
        debug = self.debug
        for p in params:
            if p.name in CFG_NAMES:
                d[p.name] = p.value
            elif p.name == 'debug':
                debug = bool(p.value)
        try:
            cfg = GapFollowConfig.from_dict(d).validate()
        except (ValueError, TypeError) as e:
            return SetParametersResult(successful=False, reason=str(e))
        self.cfg, self.debug = cfg, debug
        self._log_cfg('파라미터 변경 ' + ','.join(p.name for p in params))
        return SetParametersResult(successful=True)

    def _on_odom(self, msg):
        self.odom_speed = abs(float(msg.twist.twist.linear.x))
        self.odom_seen = True

    # ── 스캔 ──
    def _on_scan(self, scan):
        t0 = time.perf_counter()
        c = self.cfg
        steer, speed, dbg = compute_drive(
            scan.ranges, scan.angle_min, scan.angle_increment, c,
            range_min=scan.range_min, range_max=scan.range_max,
            prev_alpha=self.prev_alpha)
        self.prev_alpha = dbg.get('alpha') if dbg.get('ok') else None
        if not dbg['ok']:
            self.n_stop += 1

        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        dt = 0.05 if self.prev_stamp is None else stamp - self.prev_stamp
        dt = float(np.clip(dt, 0.0, 0.2))     # 시간 역행/긴 끊김 방어
        if c.steer_rate_limit_active:
            steer = limit_steer_rate(self.prev_steer, steer,
                                     np.deg2rad(c.max_steer_rate_deg), dt)
        base_speed = min(self.prev_speed, self.odom_speed + 0.15) if self.odom_seen else self.prev_speed
        if c.max_accel > 0.0 and speed > base_speed:
            # 정지 상태(odom=0)에서 base_speed=0.15 -> 0.17 m/s(VESC 데드존 미만) 무한 데드락 방지:
            # 1.0 m/s까지는 즉시 허용해 VESC가 안정 출발하도록 하고, 1.0 m/s 이상 구간에서 max_accel 제한 적용
            ramped = max(base_speed + c.max_accel * dt, min(speed, 0.6))
            speed = min(speed, ramped)
        self.prev_stamp = stamp
        self.prev_steer = steer
        self.prev_speed = float(speed)

        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.drive.steering_angle = float(steer)
        msg.drive.speed = float(speed)
        self.pub.publish(msg)
        dt_ms = (time.perf_counter() - t0) * 1e3

        if self.debug:
            self._publish_debug(scan, dbg)

        self.times_ms.append(dt_ms)
        now = time.monotonic()
        if now - self.last_log >= self.log_period and self.times_ms:
            a = np.asarray(self.times_ms)
            self.get_logger().info(
                f'callback {a.size}회 mean={a.mean():.2f}ms p95={np.percentile(a, 95):.2f}ms '
                f'max={a.max():.2f}ms | no_gap={self.n_stop} valid={dbg.get("valid_ratio", 0):.2f} '
                f'steer={np.rad2deg(steer):+.1f}° v={speed:.2f}')
            self.times_ms.clear()
            self.n_stop = 0
            self.last_log = now

    # ── 디버그 ──
    def _roi_scan(self, scan, arr, s0):
        m = LaserScan()
        m.header = scan.header
        m.angle_min = scan.angle_min + s0 * scan.angle_increment
        m.angle_increment = scan.angle_increment
        m.angle_max = m.angle_min + (len(arr) - 1) * scan.angle_increment
        m.time_increment = scan.time_increment
        m.scan_time = scan.scan_time
        m.range_min = scan.range_min
        m.range_max = scan.range_max
        m.ranges = np.nan_to_num(np.asarray(arr, float), nan=0.0).astype(np.float32).tolist()
        return m

    def _publish_debug(self, scan, dbg):
        if 'pre' not in dbg:          # baseline: 단계별 배열 없음
            return
        s0 = dbg['roi'][0]
        self.pub_pre.publish(self._roi_scan(scan, dbg['pre'], s0))
        self.pub_ext.publish(self._roi_scan(scan, dbg['ext'], s0))
        inc, amin = scan.angle_increment, scan.angle_min
        r = np.asarray(scan.ranges, float)

        arr = MarkerArray()
        clear = Marker()
        clear.header = scan.header
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        bp = Marker()
        bp.header = scan.header
        bp.ns, bp.id, bp.type = 'breakpoints', 0, Marker.SPHERE_LIST
        bp.scale.x = bp.scale.y = bp.scale.z = 0.08
        bp.color.r, bp.color.g, bp.color.b, bp.color.a = 1.0, 0.8, 0.0, 1.0
        bp.pose.orientation.w = 1.0
        pre = dbg['pre']
        for k in dbg.get('breakpoints', []):
            j = int(k) - s0
            d = np.fmin(pre[j], pre[j + 1]) if j + 1 < len(pre) else r[k]
            a = amin + (k + 0.5) * inc
            bp.points.append(Point(x=float(d * np.cos(a)), y=float(d * np.sin(a)), z=0.0))
        if bp.points:
            arr.markers.append(bp)
        self.pub_bp.publish(arr)

        if 'alpha' in dbg:
            t = Marker()
            t.header = scan.header
            t.ns, t.id, t.type = 'target', 0, Marker.ARROW
            t.scale.x, t.scale.y, t.scale.z = 0.05, 0.10, 0.10
            fb = dbg.get('fallback', False)
            t.color.r, t.color.g, t.color.b, t.color.a = (1.0, 0.2, 0.2, 1.0) if fb else (0.2, 0.6, 1.0, 1.0)
            d, a = float(dbg['target_dist']), float(dbg['alpha'])
            t.points = [Point(x=0.0, y=0.0, z=0.0),
                        Point(x=d * float(np.cos(a)), y=d * float(np.sin(a)), z=0.0)]
            t.pose.orientation.w = 1.0
            self.pub_target.publish(t)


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
