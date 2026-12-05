"""mode_manager_node (1205 통합주행용 사본: 팀 레포 mode_manager 패키지와 로직 동일, import 만 같은 폴더에서)

입력 : /drive_vision, /drive_lidar (AckermannDriveStamped), /scan (LaserScan)
       /mode_override (String: 'VISION' | 'LIDAR') — 디버깅용 수동 전환
출력 : /drive (AckermannDriveStamped) → f1tenth_stack의 ackermann_mux(navigation 입력)
       /mode  (String) — 현재 구간, rosbag/RViz 확인용

안전: 현재 모드의 명령이 cmd_timeout초 이상 안 들어오면 정지 명령을 보낸다.
      (조이스틱 deadman은 f1tenth_stack 쪽에서 그대로 동작)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from switch_logic import SectionSwitcher, sector_min, VISION, LIDAR  # noqa: E402


class ModeManager(Node):
    def __init__(self):
        super().__init__('mode_manager')
        p = self.declare_parameter
        p('initial_mode', VISION)
        p('wall_dist_thresh', 0.8)      # [m] 이보다 가까우면 벽으로 판단
        p('enter_count', 5)             # 양쪽 벽 연속 N스캔 → LIDAR
        p('exit_count', 10)             # 벽 없음 연속 M스캔 → VISION
        p('allow_return', True)         # 트랙이 루프면 True
        p('left_angle_deg', 90.0)       # LiDAR 좌측 방향 (센서 장착 방향 따라 확인!)
        p('right_angle_deg', -90.0)
        p('sector_half_width_deg', 10.0)
        p('cmd_timeout', 0.3)           # [s]
        p('scan_half_fov_deg', 135.0)   # ±[deg] 밖은 안 봄 (TEA 차 뒤 부품 차단, 시뮬과 같게)

        g = lambda n: self.get_parameter(n).value
        self.switcher = SectionSwitcher(
            wall_dist_thresh=g('wall_dist_thresh'),
            enter_count=g('enter_count'),
            exit_count=g('exit_count'),
            allow_return=g('allow_return'),
            initial=g('initial_mode'),
        )
        self.left_deg = g('left_angle_deg')
        self.right_deg = g('right_angle_deg')
        self.half_w = g('sector_half_width_deg')
        self.cmd_timeout = g('cmd_timeout')
        self.fov_half = g('scan_half_fov_deg')

        self.last_cmd = {VISION: None, LIDAR: None}
        self.last_stamp = {VISION: None, LIDAR: None}

        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.mode_pub = self.create_publisher(String, '/mode', 10)
        self.create_subscription(AckermannDriveStamped, '/drive_vision',
                                 lambda m: self._on_cmd(VISION, m), 10)
        self.create_subscription(AckermannDriveStamped, '/drive_lidar',
                                 lambda m: self._on_cmd(LIDAR, m), 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/mode_override', self._on_override, 10)
        self.create_timer(0.02, self._tick)  # 50 Hz

        self.get_logger().info(f'mode_manager 시작, 초기 모드 = {self.switcher.mode}')

    def _on_cmd(self, source, msg):
        self.last_cmd[source] = msg
        self.last_stamp[source] = self.get_clock().now()

    def _on_scan(self, scan):
        args = (scan.ranges, scan.angle_min, scan.angle_increment)
        kw = dict(range_min=scan.range_min, range_max=scan.range_max, fov_half_deg=self.fov_half)
        left = sector_min(*args, self.left_deg, self.half_w, **kw)
        right = sector_min(*args, self.right_deg, self.half_w, **kw)
        prev = self.switcher.mode
        mode = self.switcher.update(left, right)
        if mode != prev:
            self.get_logger().info(
                f'구간 전환 {prev} → {mode} (L={left:.2f} m, R={right:.2f} m)')

    def _on_override(self, msg):
        self.switcher.force(msg.data.strip().upper())
        self.get_logger().warn(f'수동 전환 → {self.switcher.mode}')

    def _tick(self):
        mode = self.switcher.mode
        self.mode_pub.publish(String(data=mode))

        stamp = self.last_stamp[mode]
        fresh = (stamp is not None and
                 (self.get_clock().now() - stamp).nanoseconds * 1e-9 < self.cmd_timeout)
        if fresh:
            out = self.last_cmd[mode]
        else:
            out = AckermannDriveStamped()  # speed 0, steer 0 → 정지
        out.header.stamp = self.get_clock().now().to_msg()
        self.drive_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
