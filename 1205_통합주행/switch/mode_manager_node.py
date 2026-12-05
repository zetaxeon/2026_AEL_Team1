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
from switch_logic import SectionSwitcher, sector_min, VISION, LIDAR, EXIT  # noqa: E402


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
        p('scan_half_fov_deg', 135.0)
        # (1205 통합 추가) 카메라 테이프 놓침 → 라이다. 0.0 = 끔
        p('lane_lost_wall_dist', 0.0)   # [m] 한쪽 벽이라도 이 안이면
        p('lane_lost_s', 0.3)           # [s] 카메라 'lost' 가 이만큼 이어지면 놓친 것으로
        p('camera_status_topic', '/camera_lane/status')
        p('return_needs_lane', False)   # LIDAR → VISION 복귀는 카메라가 테이프를 다시 볼 때만
        p('lane_ok_s', 0.5)
        p('lane_lost_needs_both', False)
        p('exit_clear_dist', 0.0)       # [m] 덕트 출구 판정 (좌우 둘 다 이보다 멂). 0 = 끔
        p('exit_clear_count', 3)
        p('exit_open_dist', 0.0)        # [m] 한쪽만 이보다 멀어도 출구. 0 = 끔
        p('exit_speed', 0.5)            # [m/s] EXIT 동안 직진 속도
        p('exit_max_m', 2.0)            # [m] 이만큼 가도 테이프를 못 잡으면 정지
        p('exit_lane_seen_s', 0.2)      # [s] EXIT 에서 카메라 'ok' 가 이만큼 이어지면 카메라로
        p('exit_needs_both', False)     # EXIT → 카메라는 exit_accept 에 든 검출일 때만
        p('exit_accept', ['ok_both'])   # 예: ['ok_both', 'ok_right'] (출구 뒤가 왼쪽 코너면 바깥 = 오른쪽 테이프)
        p('exit_slow_speed', 0.0)       # [m/s] EXIT 에서 카메라로 넘긴 뒤 exit_slow_s 동안 이 속도로 제한. 0 = 끔
        p('exit_slow_s', 0.0)  # 놓침 전환에 양쪽 벽 모두 lane_lost_wall_dist 안             # [s] 카메라 'ok' 가 이만큼 이어져야 '다시 봄'   # ±[deg] 밖은 안 봄 (TEA 차 뒤 부품 차단, 시뮬과 같게)

        g = lambda n: self.get_parameter(n).value
        self.switcher = SectionSwitcher(
            wall_dist_thresh=g('wall_dist_thresh'),
            enter_count=g('enter_count'),
            exit_count=g('exit_count'),
            allow_return=g('allow_return'),
            initial=g('initial_mode'),
            lane_lost_wall_dist=g('lane_lost_wall_dist'),
            return_needs_lane=g('return_needs_lane'),
            lane_lost_needs_both=g('lane_lost_needs_both'),
            exit_clear_dist=g('exit_clear_dist'), exit_clear_count=g('exit_clear_count'), exit_open_dist=g('exit_open_dist'),
        )
        self.exit_speed = g('exit_speed'); self.exit_max_m = g('exit_max_m'); self.exit_lane_seen_s = g('exit_lane_seen_s'); self.exit_since = None
        self.lane_lost_s = g('lane_lost_s'); self.lane_ok_s = g('lane_ok_s'); self.cam_ok_since = None
        self.exit_needs_both = g('exit_needs_both'); self.cam_both_since = None; self.exit_accept = set(g('exit_accept'))
        self.exit_slow_speed = g('exit_slow_speed'); self.exit_slow_s = g('exit_slow_s'); self.exit_handover_t = None
        self.cam_status = None; self.cam_status_t = None; self.cam_lost_since = None; self.cam_was_ok = False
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
        self.create_subscription(String, g('camera_status_topic'), self._on_cam_status, 10)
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
        lost = self._lane_lost()
        mode = self.switcher.update(left, right, lane_lost=lost, lane_ok=self._lane_ok(), lane_seen=self._lane_seen_exit())
        if mode == EXIT and prev == LIDAR:      # 출구 직진 예산(exit_max_m)은 덕트에서 나올 때 한 번 시작, 재진입은 이어서
            self.exit_since = self.get_clock().now().nanoseconds * 1e-9
        if mode != prev:
            why = ' [카메라 테이프 놓침]' if (prev == VISION and mode == LIDAR and lost) else ''
            self.get_logger().info(
                f'구간 전환 {prev} → {mode} (L={left:.2f} m, R={right:.2f} m){why}')
            if prev == EXIT and mode == VISION:
                self.exit_handover_t = self.get_clock().now().nanoseconds * 1e-9
            if not (prev == EXIT and mode == VISION):   # EXIT→VISION 은 방금 테이프를 봤으니 유지
                self.cam_was_ok = False   # 다음 구간에서 카메라가 다시 테이프를 봐야 놓침 판정

    def _on_cam_status(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.cam_status, self.cam_status_t = msg.data, now
        if msg.data.startswith('ok'):
            self.cam_was_ok = True; self.cam_lost_since = None
            if self.cam_ok_since is None:
                self.cam_ok_since = now
            if msg.data in self.exit_accept:
                if self.cam_both_since is None:
                    self.cam_both_since = now
            else:
                self.cam_both_since = None
        elif msg.data == 'lost':
            self.cam_ok_since = None; self.cam_both_since = None
            if self.cam_lost_since is None:
                self.cam_lost_since = now
        else:                      # no_image 등: 놓침 아님 (카메라 고장은 그냥 정지)
            self.cam_lost_since = None; self.cam_ok_since = None; self.cam_both_since = None

    def _lane_ok(self, need_s=None):
        """카메라가 테이프를 lane_ok_s 이상 계속 보고 있음 (상태 토픽이 0.5 s 넘게 끊기면 아님)"""
        now = self.get_clock().now().nanoseconds * 1e-9
        fresh = self.cam_status_t is not None and now - self.cam_status_t < 0.5
        need = self.lane_ok_s if need_s is None else need_s
        return fresh and self.cam_ok_since is not None and now - self.cam_ok_since >= need

    def _lane_seen_exit(self):
        """EXIT 에서 카메라로 넘길 조건: exit_lane_seen_s 동안 계속 'ok' (exit_needs_both 면 'ok_both')"""
        if not self.exit_needs_both:
            return self._lane_ok(self.exit_lane_seen_s)
        now = self.get_clock().now().nanoseconds * 1e-9
        fresh = self.cam_status_t is not None and now - self.cam_status_t < 0.5
        return fresh and self.cam_both_since is not None and now - self.cam_both_since >= self.exit_lane_seen_s

    def _lane_lost(self):
        """VISION 구간에서 테이프를 본 적이 있고, 그 뒤 'lost' 가 lane_lost_s 이상 이어짐 (상태 토픽이 0.5 s 넘게 끊기면 아님)"""
        now = self.get_clock().now().nanoseconds * 1e-9
        fresh = self.cam_status_t is not None and now - self.cam_status_t < 0.5
        return (fresh and self.cam_was_ok and self.cam_status == 'lost' and self.cam_lost_since is not None
                and now - self.cam_lost_since >= self.lane_lost_s)

    def _on_override(self, msg):
        self.switcher.force(msg.data.strip().upper())
        self.get_logger().warn(f'수동 전환 → {self.switcher.mode}')

    def _tick(self):
        mode = self.switcher.mode
        self.mode_pub.publish(String(data=mode))
        if mode == EXIT:            # 덕트 출구: 직진 (exit_max_m 까지), 그 뒤 정지
            out = AckermannDriveStamped()
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.exit_since is not None and (now - self.exit_since) * self.exit_speed < self.exit_max_m:
                out.drive.speed = float(self.exit_speed)
            out.header.stamp = self.get_clock().now().to_msg()
            self.drive_pub.publish(out)
            return

        stamp = self.last_stamp[mode]
        fresh = (stamp is not None and
                 (self.get_clock().now() - stamp).nanoseconds * 1e-9 < self.cmd_timeout)
        if fresh:
            out = self.last_cmd[mode]
            now = self.get_clock().now().nanoseconds * 1e-9
            if (mode == VISION and self.exit_slow_speed > 0.0 and self.exit_handover_t is not None
                    and now - self.exit_handover_t < self.exit_slow_s and out.drive.speed > self.exit_slow_speed):
                slow = AckermannDriveStamped(); slow.drive.steering_angle = out.drive.steering_angle
                slow.drive.speed = float(self.exit_slow_speed); out = slow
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
