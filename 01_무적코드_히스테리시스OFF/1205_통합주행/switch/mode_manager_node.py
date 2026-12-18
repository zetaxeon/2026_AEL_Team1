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

import json
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from switch_logic import SectionSwitcher, ScoreSwitcher, sector_min, VISION, LIDAR, EXIT, APPROACH  # noqa: E402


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
        p('approach_wall_dist', 0.0)    # [m] 테이프 놓침 + 한쪽 벽이 이 안 → APPROACH. 0 = 끔
        p('approach_speed', 0.6)        # [m/s]
        p('approach_max_steer', 0.1)    # [rad] 놓치기 직전 카메라 조향을 이 안으로 잘라 유지
        p('approach_max_m', 2.0)        # [m] 이만큼 가도 통로에 못 들어가면 정지
        p('exit_open_dist', 0.0)        # [m] 한쪽만 이보다 멀어도 출구. 0 = 끔
        p('exit_speed', 0.5)            # [m/s] EXIT 동안 직진 속도
        p('exit_max_m', 2.0)            # [m] 이만큼 가도 테이프를 못 잡으면 정지
        p('exit_lane_seen_s', 0.2)      # [s] EXIT 에서 카메라 'ok' 가 이만큼 이어지면 카메라로
        p('exit_needs_both', False)     # EXIT → 카메라는 exit_accept 에 든 검출일 때만
        p('exit_accept', ['ok_both'])   # 예: ['ok_both', 'ok_right'] (출구 뒤가 왼쪽 코너면 바깥 = 오른쪽 테이프)
        p('exit_slow_speed', 0.0)       # [m/s] EXIT 에서 카메라로 넘긴 뒤 exit_slow_s 동안 이 속도로 제한. 0 = 끔
        p('exit_slow_s', 0.0)  # 놓침 전환에 양쪽 벽 모두 lane_lost_wall_dist 안             # [s] 카메라 'ok' 가 이만큼 이어져야 '다시 봄'   # ±[deg] 밖은 안 봄 (TEA 차 뒤 부품 차단, 시뮬과 같게)
        p('use_score_switch', False)    # True: 신뢰도 점수 + score_hold_s 히스테리시스 전환
        p('score_hold_s', 0.2)          # [s] 상대 점수가 margin 이상 유지되어야 전환
        p('score_margin', 10.0)         # 전환에 필요한 최소 점수 차
        p('score_blend_s', 0.2)         # [s] 전환 직후 조향 부드럽게 보간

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
            exit_clear_dist=g('exit_clear_dist'), exit_clear_count=g('exit_clear_count'), exit_open_dist=g('exit_open_dist'), approach_wall_dist=g('approach_wall_dist'),
        )
        self.exit_speed = g('exit_speed'); self.exit_max_m = g('exit_max_m'); self.exit_lane_seen_s = g('exit_lane_seen_s'); self.exit_since = None
        self.approach_speed = g('approach_speed'); self.approach_max_steer = g('approach_max_steer'); self.approach_max_m = g('approach_max_m')
        self.approach_since = None; self.approach_steer = 0.0; self.vision_moving_steer = 0.0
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

        self.use_score_switch = bool(g('use_score_switch'))
        self.score_blend_s = float(g('score_blend_s'))
        self.score_switcher = ScoreSwitcher(
            initial=g('initial_mode'),
            hold_s=g('score_hold_s'),
            margin=g('score_margin'),
        )
        self.blend_from_steer = 0.0
        self.blend_since = None
        self.last_out_steer = 0.0
        self.last_fwd_left = 99.0
        self.last_fwd_right = 99.0
        self.last_front_dist = 0.0
        self.lidar_zero_since = None
        self.last_lidar_moving_cmd = None
        self.score_pub = self.create_publisher(String, '/mode_score', 10)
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
        if source == VISION and msg.drive.speed > 0.0:
            self.vision_moving_steer = msg.drive.steering_angle   # 카메라가 정지 명령(0,0)을 내기 전 마지막 조향
        elif source == LIDAR and msg.drive.speed > 0.05:
            self.last_lidar_moving_cmd = msg
            self.lidar_zero_since = None
        self.last_cmd[source] = msg
        self.last_stamp[source] = self.get_clock().now()

    def _on_scan(self, scan):
        args = (scan.ranges, scan.angle_min, scan.angle_increment)
        kw = dict(range_min=scan.range_min, range_max=scan.range_max, fov_half_deg=self.fov_half)
        left = sector_min(*args, self.left_deg, self.half_w, **kw)
        right = sector_min(*args, self.right_deg, self.half_w, **kw)
        fwd_left = sector_min(*args, 45.0, 22.0, **kw)
        fwd_right = sector_min(*args, -45.0, 22.0, **kw)
        front = sector_min(*args, 0.0, 15.0, **kw)
        self.last_front_dist = front
        self.last_fwd_left = fwd_left
        self.last_fwd_right = fwd_right
        if self.use_score_switch:
            now = self.get_clock().now().nanoseconds * 1e-9
            cam_fresh = self.cam_status_t is not None and (now - self.cam_status_t) < 0.5
            cam_ok_dur = (now - self.cam_ok_since) if (cam_fresh and self.cam_ok_since is not None) else 0.0
            v_st = self.last_stamp[VISION]
            v_fresh = v_st is not None and (self.get_clock().now() - v_st).nanoseconds * 1e-9 < self.cmd_timeout
            v_spd = float(self.last_cmd[VISION].drive.speed) if (v_fresh and self.last_cmd[VISION] is not None) else 0.0
            l_st = self.last_stamp[LIDAR]
            l_fresh = l_st is not None and (self.get_clock().now() - l_st).nanoseconds * 1e-9 < self.cmd_timeout
            l_spd = float(self.last_cmd[LIDAR].drive.speed) if (l_fresh and self.last_cmd[LIDAR] is not None) else 0.0
            prev = self.score_switcher.mode
            mode = self.score_switcher.update(
                now, left, right, cam_status=self.cam_status, cam_fresh=cam_fresh,
                cam_ok_dur=cam_ok_dur, vision_cmd_fresh=v_fresh, vision_cmd_speed=v_spd,
                lidar_cmd_fresh=l_fresh, fwd_left_dist=fwd_left, fwd_right_dist=fwd_right,
                lidar_cmd_speed=l_spd, front_dist=front,
            )
            self.switcher.mode = mode
            self.score_pub.publish(String(data=json.dumps({
                'mode': mode,
                'vision': self.score_switcher.last_scores[VISION],
                'lidar': self.score_switcher.last_scores[LIDAR],
                'hold_s': self.score_switcher.last_hold_s,
                'left': round(left, 2) if left < 99 else 99.0,
                'right': round(right, 2) if right < 99 else 99.0,
                'fwd_left': round(fwd_left, 2) if fwd_left < 99 else 99.0,
                'fwd_right': round(fwd_right, 2) if fwd_right < 99 else 99.0,
            })))
            if mode != prev:
                if prev == LIDAR and mode == VISION:
                    self.exit_handover_t = now
                if False and prev == VISION and mode == LIDAR:
                    self.blend_from_steer = self.last_out_steer
                    self.blend_since = now
                else:
                    self.blend_since = None
                self.get_logger().info(
                    f'[점수전환] {prev} → {mode} (V={self.score_switcher.last_scores[VISION]}, '
                    f'L={self.score_switcher.last_scores[LIDAR]}, L_wall={left:.2f}m, R_wall={right:.2f}m, fwdL={fwd_left:.2f}m, fwdR={fwd_right:.2f}m)')
            return
        prev = self.switcher.mode
        lost = self._lane_lost()
        mode = self.switcher.update(left, right, lane_lost=lost, lane_ok=self._lane_ok(), lane_seen=self._lane_seen_exit())
        if mode == APPROACH and prev != APPROACH:
            self.approach_since = self.get_clock().now().nanoseconds * 1e-9
            self.approach_steer = max(-self.approach_max_steer, min(self.approach_max_steer, self.vision_moving_steer))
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
        target = msg.data.strip().upper()
        self.switcher.force(target)
        self.score_switcher.force(target)
        self.get_logger().warn(f'수동 전환 → {self.switcher.mode}')

    def _tick(self):
        mode = self.switcher.mode
        self.mode_pub.publish(String(data=mode))
        if mode == APPROACH:        # 덕트 입구: 놓치기 직전 조향(잘라서)으로 천천히 (approach_max_m 까지), 그 뒤 정지
            out = AckermannDriveStamped()
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.approach_since is not None and (now - self.approach_since) * self.approach_speed < self.approach_max_m:
                out.drive.speed = float(self.approach_speed); out.drive.steering_angle = float(self.approach_steer)
            out.header.stamp = self.get_clock().now().to_msg()
            self.drive_pub.publish(out)
            return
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
        if self.use_score_switch:
            now = self.get_clock().now().nanoseconds * 1e-9
            # 덕트 입구 깔때기 진입(fwdL<1.0 & fwdR<1.0) 또는 카메라 놓침 시:
            # 양쪽 옆벽 < 1.3m 들어가기 전에는 라이다가 바깥 7~10m 로비로 ±20° 꺾으므로
            # 조향각 0.0° 직진(1.15 m/s)으로 0.3초 밀어 넣어 양쪽 벽 안으로 안전 진입!
            cam_lost_now = (mode == VISION and (not fresh or out.drive.speed <= 0.01 or self.cam_status == 'lost'))
            in_funnel_mouth = (mode == VISION and self.last_fwd_left < 1.0 and self.last_fwd_right < 1.0)
            if cam_lost_now or in_funnel_mouth:
                other = LIDAR
                ost = self.last_stamp[other]
                ofresh = ost is not None and (self.get_clock().now() - ost).nanoseconds * 1e-9 < self.cmd_timeout
                if ofresh and self.score_switcher.last_scores.get(other, 0.0) > 0.0 and self.last_cmd[other] is not None and self.last_cmd[other].drive.speed > 0.01:
                    out = self.last_cmd[other]
                else:
                    zero_st = AckermannDriveStamped()
                    zero_st.drive.steering_angle = 0.0
                    if in_funnel_mouth or min(self.last_fwd_left, self.last_fwd_right) < 1.3:
                        zero_st.drive.speed = 1.15  # 덕트 입구 직진 진입 (진입/라이다 속도와 일치)
                    else:
                        zero_st.drive.speed = 0.0   # 트인 바닥에서 둘 다 놓침 -> 조향 0° 정지
                    out = zero_st
                    self.blend_since = None
            elif mode == LIDAR and fresh and self.last_fwd_left > 2.5 and self.last_fwd_right > 2.5:
                # 덕트 출구 전방 대각선 양쪽이 다 열렸는데 카메라가 아직 못 잡은 구간:
                # gap_follow가 바깥 빈 로비로 ±15° 꺾는 것을 막고 조향 0.0° 직진 탈출
                straight_exit = AckermannDriveStamped()
                straight_exit.drive.steering_angle = 0.0
                straight_exit.drive.speed = min(float(out.drive.speed), 1.3) if out.drive.speed > 0.01 else 1.15
                out = straight_exit
            elif mode == LIDAR and fresh and out.drive.speed <= 0.01 and self.last_front_dist > 0.6:
                # 전방이 뚫려 있는데(front > 0.6m) LIDAR가 1~2프레임(0.15s 미만) 순간 0.00을 내는 글리치로
                # VESC cmd_erpm이 0 리셋되어 멈추는 것 방지 (0.15s 이상 지속되거나 front <= 0.6m면 정상 정지)
                if self.lidar_zero_since is None:
                    self.lidar_zero_since = now
                if (now - self.lidar_zero_since) < 0.15 and self.last_lidar_moving_cmd is not None:
                    hold = AckermannDriveStamped()
                    hold.drive.steering_angle = self.last_lidar_moving_cmd.drive.steering_angle
                    hold.drive.speed = min(float(self.last_lidar_moving_cmd.drive.speed), 1.2)
                    out = hold
            if self.blend_since is not None and self.score_blend_s > 0.0:
                alpha_b = (now - self.blend_since) / self.score_blend_s
                if 0.0 <= alpha_b < 1.0:
                    blended = AckermannDriveStamped()
                    blended.drive.speed = out.drive.speed
                    blended.drive.steering_angle = self.blend_from_steer + alpha_b * (out.drive.steering_angle - self.blend_from_steer)
                    out = blended
                else:
                    self.blend_since = None
            self.last_out_steer = float(out.drive.steering_angle)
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
