#!/usr/bin/env python3
"""Camera lane follower for the tape track (ROS 2 Humble, rclpy).

Pipeline per image: bayer_rggb8 -> BGR (cv2.COLOR_BayerBG2BGR) -> 640x400 INTER_AREA -> lane_auto
(undistort, yellow tape, measured-floor transform) -> target on the centreline at r = 1.5 m (else 1.25,
else 2.0) -> pure pursuit -> ackermann_msgs/AckermannDriveStamped.

Safety:
  * dry_run (default true) publishes to /camera_lane/drive_preview, NOT to the drive chain.
  * With dry_run:=false it publishes to /drive_auto, which the existing deadman_gate passes on only
    while RB is held; LB teleop keeps priority in ackermann_mux.
  * A 20 Hz watchdog publishes speed 0 when no image arrived for image_timeout_s or no valid target
    for target_timeout_s (also enforced by the gate's own 0.3 s timeout).
  * speed is capped by MAX_SPEED_CAP (2.0 m/s) whatever the parameter says.
  * lost_crawl_m > 0 (default 0 = off): after losing the lane, creep on at lost_crawl_speed with the
    last steering for that distance, then stop (see the parameter comment).

Run (files lane_auto.py, lane_follower_core.py and this script in one folder):
  python3 camera_lane_follower.py --ros-args -p ost_path:=/path/ost.yaml \
      -p ground_transform_path:=/path/H_i2g_candidate_640.npy
"""
import sys, time, math
from pathlib import Path
import numpy as np, cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
from rcl_interfaces.msg import SetParametersResult
sys.path.insert(0, str(Path(__file__).resolve().parent))
import lane_auto as la
from lane_follower_core import LaneFollowerCore

MAX_SPEED_CAP = 3.5

class DarkFallbackLabeler:
    """Wraps lane_auto.LaneLabeler with two fixes found on the car (12/5), both no-ops when lane_auto already works:

    1. dark floor: only when no radius gives a target, retry with a lower HSV value floor (v_min). After the duct the
       floor is dark and the tape reads V ~80 (floor V ~29), below the normal 120.
    2. single-tape side memory: when only one tape is seen, keep the side it had in the previous frames (gap < hold_s)
       instead of re-seeding it from the sign of y. At the corner right after the duct the one visible tape crosses in
       front of the car; re-seeding flipped it left -> right and the target jumped -0.3 -> +0.9 m (drove off the tape).
    """
    def __init__(self, lab, v_min, hold_s=0.5):
        self.lab, self.v_min, self.hold_s, self.used, self.flips_fixed = lab, int(v_min), float(hold_s), 0, 0
        self.side, self.side_t, self.last_xy = None, None, None

    @staticmethod
    def _found(d):
        return any(d.get(r, {}).get('method', 'none') != 'none' for r in la.RADII)

    @staticmethod
    def _best_xy(d):
        for r in (1.5, 1.25, 2.0):
            rec = d.get(r, {})
            if rec.get('method', 'none') != 'none' and 'x' in rec and 'y' in rec:
                return (float(rec['x']), float(rec['y']))
        return None

    def label_image(self, img, t=None):
        d = self.lab.label_image(img)
        L0, R0 = d['masks']
        both0 = bool(L0.any()) and bool(R0.any())
        if self.v_min > 0 and (not self._found(d) or not both0):
            lo = la.HSV_LO
            try:
                la.HSV_LO = (lo[0], lo[1], self.v_min); d2 = self.lab.label_image(img)
            finally:
                la.HSV_LO = lo
            if self._found(d2):
                L2, R2 = d2['masks']
                both2 = bool(L2.any()) and bool(R2.any())
                px0 = int(L0.sum()) + int(R0.sum())
                px2 = int(L2.sum()) + int(R2.sum())
                if (not self._found(d)) or both2 or (px2 > px0 * 1.5):
                    self.used += 1; d = d2
        if self.hold_s <= 0:
            return d
        t = time.monotonic() if t is None else t
        L, R = d['masks']; hasL, hasR = bool(L.any()), bool(R.any())
        if hasL and hasR:
            self.side = None
        elif hasL or hasR:
            now_side = 'L' if hasL else 'R'
            if self.side is not None and self.side != now_side and t - self.side_t < self.hold_s:
                M = L if hasL else R; Z = np.zeros_like(M)
                L2, R2 = (M, Z) if self.side == 'L' else (Z, M)
                d2 = la.targets_from_sides(L2, R2, self.lab.fov)
                xy_new = self._best_xy(d)
                xy_hold = self._best_xy(d2)
                # 직전 목표점(self.last_xy)에 더 가까운 해석을 선택:
                # - 코너 중 바깥 테이프가 중앙을 가로지를 때: hold(d2)가 직전 점과 연속 -> hold 채택 (코너 이탈 방지)
                # - 코너 직후 반대쪽 새 테이프로 전환될 때: new(d)가 직전 점과 연속 -> new 채택 (+19.5° 좌쏠림 방지)
                keep_old = True
                if self.last_xy is not None and xy_new is not None and xy_hold is not None:
                    px, py = self.last_xy
                    dist_new = (xy_new[0] - px) ** 2 + (xy_new[1] - py) ** 2
                    dist_hold = (xy_hold[0] - px) ** 2 + (xy_hold[1] - py) ** 2
                    keep_old = dist_hold <= dist_new
                    # 오라벨링 고착 방지: hold 결과가 차선 밖(|y|>0.55m)으로 튀는데 new가 훨씬 중앙 쪽이면 hold 포기
                    if keep_old and abs(xy_hold[1]) > 0.55 and abs(xy_new[1]) + 0.20 < abs(xy_hold[1]):
                        keep_old = False
                elif xy_hold is None and xy_new is not None:
                    keep_old = False
                if keep_old:
                    for k in ('ambiguous_pieces', 'dropped_pieces'): d2[k] = d.get(k)
                    d2['masks'] = (L2, R2); d = d2; self.flips_fixed += 1
                    self.side_t = t
                else:
                    self.side = now_side
                    self.side_t = t
            else:
                self.side = now_side
                self.side_t = t
        xy_out = self._best_xy(d)
        if xy_out is not None:
            self.last_xy = xy_out
        return d


class CameraLaneFollower(Node):
    def __init__(self):
        super().__init__('camera_lane_follower')
        P = self.declare_parameter
        P('ost_path', ''); P('ground_transform_path', '')
        P('image_topic', '/flir_camera/image_raw'); P('drive_topic', '/drive_auto')
        P('dry_run', True); P('speed', 0.5); P('min_speed', 0.3); P('max_steer', 0.20)
        P('wheelbase', 0.335); P('image_timeout_s', 0.3); P('target_timeout_s', 0.3)
        P('max_jump_m', 0.25); P('smooth', 0.5); P('steer_offset_deg', 0.0); P('log_period_s', 2.0)
        P('accel', 0.8); P('decel', 3.0)
        # Lane-lost crawl (default off): after the target goes stale, keep the last steering at
        # lost_crawl_speed for lost_crawl_m metres (time x speed), then stop. Gives the LiDAR mode
        # switch time to see the duct walls instead of stopping just before them. No image -> stop at once.
        P('lost_crawl_m', 0.0); P('lost_crawl_speed', 0.3); P('lost_crawl_max_steer', 0.1)
        # crawl only after the lane was tracked continuously this long (straight run into the duct entry).
        # A short, shaky track (e.g. leaving the duct at an angle) means stop instead (12/5: crawled off the tape)
        P('lost_crawl_min_track_s', 2.0)
        # ...and only when the car was going nearly straight (duct entry ~+0.05..+0.09 rad). Losing the lane in a curve
        # and creeping straight drives off the outside (12/5 run 10: lost at +0.28 rad after the duct exit)
        P('lost_crawl_entry_max_steer', 0.12)
        # debug: save what the camera saw when it has no valid target (max 2 per s, 400 files). '' = off
        P('debug_lost_dir', '')
        # retry with this HSV value floor when nothing is found (dark floor after the duct). 0 = off
        P('dark_v_min', 0)
        P('corner_lookahead_first', 0.0)   # [m] in corners try this circle first (0 = off, keep 1.5 -> 1.25 -> 2.0)
        P('corner_steer', 0.15)            # [rad] |last steering| above this counts as a corner
        P('single_side_hold_s', 0.5)   # keep a lone tape's side for this long (0 = off)
        # debug: save every frame (with or without target) at this period, name has ok/target. 0 = off
        P('debug_all_period_s', 0.0)
        g = lambda n: self.get_parameter(n).value
        if not g('ost_path') or not g('ground_transform_path'):
            raise SystemExit('set ost_path and ground_transform_path')
        speed = min(float(g('speed')), MAX_SPEED_CAP)
        self.labeler = DarkFallbackLabeler(la.LaneLabeler(g('ost_path'), np.load(g('ground_transform_path'))), g('dark_v_min'), g('single_side_hold_s'))
        self.core = LaneFollowerCore(self.labeler,
                                     wheelbase=g('wheelbase'), speed=speed, min_speed=min(g('min_speed'), speed),
                                     max_steer=g('max_steer'), max_jump_m=g('max_jump_m'), smooth=g('smooth'),
                                     target_timeout_s=g('target_timeout_s'), accel=g('accel'), decel=g('decel'),
                                     corner_radii=((float(g('corner_lookahead_first')),) + tuple(r for r in (1.5, 1.25, 2.0) if abs(r - float(g('corner_lookahead_first'))) > 1e-6)) if float(g('corner_lookahead_first')) > 0 else None,
                                     corner_steer=float(g('corner_steer')))
        self.image_timeout = float(g('image_timeout_s'))
        self.steer_offset_rad = float(np.deg2rad(float(g('steer_offset_deg'))))
        topic = '/camera_lane/drive_preview' if g('dry_run') else g('drive_topic')
        self.pub = self.create_publisher(AckermannDriveStamped, topic, 10)
        self.pub_target = self.create_publisher(PointStamped, '/camera_lane/target', 10)
        # 20 Hz: 'ok' | 'lost' (사진은 오는데 믿을 목표점 없음) | 'no_image'. mode_manager 가 테이프 놓침 판정에 씀
        self.pub_status = self.create_publisher(String, '/camera_lane/status', 10)
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Image, g('image_topic'), self.on_image, qos)
        self.create_timer(0.05, self.watchdog)
        self.create_timer(float(g('log_period_s')), self.report)
        self.last_image_rx = None; self.stopped = True
        self.crawl_m = max(0.0, float(g('lost_crawl_m'))); self.crawl_speed = max(0.0, min(float(g('lost_crawl_speed')), speed))
        self.last_steer = None; self.lost_since = None; self.crawling = False; self.last_method = None
        self.crawl_max_steer = abs(float(g('lost_crawl_max_steer')))
        self.crawl_entry_steer = abs(float(g('lost_crawl_entry_max_steer'))); self.crawl_min_track = float(g('lost_crawl_min_track_s')); self.ok_run_start = None; self.last_ok_rx = None; self.crawl_allowed = False
        self.dbg_dir = str(g('debug_lost_dir')); self.dbg_last = 0.0; self.dbg_n = 0
        if self.dbg_dir: Path(self.dbg_dir).mkdir(parents=True, exist_ok=True)
        self.dbg_all = float(g('debug_all_period_s')); self.dbg_all_last = 0.0
        self.stats = dict(frames=0, ok=0, proc=[], e2e=[], radii={}, reasons={}, stops=0)
        self.get_logger().warn(f"publishing to {topic} (dry_run={g('dry_run')}), straight {speed:.2f} / corner {min(g('min_speed'), speed):.2f} m/s, max_steer {g('max_steer'):.2f} rad")
        self.add_on_set_parameters_callback(self._on_set_params)

    def _on_set_params(self, params):
        for p in params:
            if p.name == 'speed':
                self.core.speed = max(0.3, min(float(p.value), MAX_SPEED_CAP))
                self.core.min_speed = min(self.core.min_speed, self.core.speed)
            elif p.name == 'min_speed':
                self.core.min_speed = max(0.3, min(float(p.value), self.core.speed))
            elif p.name == 'accel':
                self.core.accel = max(0.2, min(float(p.value), 6.0))
            elif p.name == 'decel':
                self.core.decel = max(0.5, min(float(p.value), 8.0))
            elif p.name == 'max_steer':
                self.core.max_steer = max(0.10, min(float(p.value), 0.45))
            elif p.name == 'steer_offset_deg':
                self.steer_offset_rad = float(np.deg2rad(max(-5.0, min(5.0, float(p.value)))))
        self.get_logger().info(
            f"[live param] speed={self.core.speed:.2f} min_speed={self.core.min_speed:.2f} "
            f"accel={self.core.accel:.2f} decel={self.core.decel:.2f}"
        )
        return SetParametersResult(successful=True)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish(self, speed, steer, stamp=None):
        m = AckermannDriveStamped()
        m.header.stamp = stamp or self.get_clock().now().to_msg(); m.header.frame_id = 'base_link'
        adj_steer = float(np.clip(float(steer) + self.steer_offset_rad, -self.core.max_steer, self.core.max_steer)) if float(speed) > 0.0 else float(steer)
        m.drive.speed = float(speed); m.drive.steering_angle = adj_steer
        self.pub.publish(m)

    def on_image(self, msg):
        t0 = time.perf_counter(); now = self.now_s(); self.last_image_rx = now
        if msg.encoding != 'bayer_rggb8':
            self.get_logger().error(f'unexpected encoding {msg.encoding}', throttle_duration_sec=5.0); return
        mosaic = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
        bgr = cv2.resize(cv2.cvtColor(mosaic, cv2.COLOR_BayerBG2BGR), la.WORK, interpolation=cv2.INTER_AREA)
        o = self.core.process(bgr, now)
        st = self.stats; st['frames'] += 1
        if self.dbg_dir and self.dbg_all > 0 and now - self.dbg_all_last >= self.dbg_all:
            self.dbg_all_last = now
            tag = f"ok_{o['method'][:5]}_x{o['x']:.2f}_y{o['y']:+.2f}_r{o['r']}" if o['ok'] else f"no_{o.get('reason', '')}"
            cv2.imwrite(f"{self.dbg_dir}/all_{now:.2f}_{tag}.jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if o['ok']:
            self.publish(o['speed'], o['steer']); self.stopped = False
            self.last_steer = o['steer']; self.lost_since = None; self.crawling = False; self.last_method = o['method']
            if self.last_ok_rx is None or now - self.last_ok_rx > float(self.get_parameter('target_timeout_s').value):
                self.ok_run_start = now
            self.last_ok_rx = now
            st['ok'] += 1; st['radii'][o['r']] = st['radii'].get(o['r'], 0) + 1
            pt = PointStamped(); pt.header.stamp = msg.header.stamp; pt.header.frame_id = 'base_link'
            pt.point.x, pt.point.y = o['x'], o['y']; self.pub_target.publish(pt)
        else:
            st['reasons'][o['reason']] = st['reasons'].get(o['reason'], 0) + 1
            if self.dbg_dir and now - self.dbg_last >= 0.5 and self.dbg_n < 400:
                self.dbg_last = now; self.dbg_n += 1
                cv2.imwrite(f"{self.dbg_dir}/lost_{now:.2f}.jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
        st['proc'].append((time.perf_counter() - t0) * 1e3)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp > 0: st['e2e'].append((self.now_s() - stamp) * 1e3)

    def watchdog(self):
        now = self.now_s()
        no_image = self.last_image_rx is None or now - self.last_image_rx > self.image_timeout
        stale = self.core.stale(now)
        # 'ok_both' = the last accepted target came from both tapes (mode_manager uses it at the duct exit)
        st = 'ok_both' if self.last_method == 'both' else ('ok_left' if self.last_method == 'left_only' else ('ok_right' if self.last_method == 'right_only' else 'ok'))
        self.pub_status.publish(String(data='no_image' if no_image else ('lost' if stale else st)))
        if stale and not no_image and self.crawl_m > 0.0 and self.crawl_speed > 0.0 and self.last_steer is not None:
            if self.lost_since is None:
                self.lost_since = now
                tracked = (self.last_ok_rx - self.ok_run_start) if (self.last_ok_rx is not None and self.ok_run_start is not None) else 0.0
                straight = abs(self.last_steer) <= self.crawl_entry_steer
                self.crawl_allowed = tracked >= self.crawl_min_track and straight
                if not self.crawl_allowed:
                    why = f'only {tracked:.1f} s of tracking' if tracked < self.crawl_min_track else f'steering {self.last_steer:+.2f} rad (curve)'
                    self.get_logger().warn(f'lane lost after {why}: no crawl, stop')
            if self.crawl_allowed and (now - self.lost_since) * self.crawl_speed < self.crawl_m:
                self.publish(self.crawl_speed, max(-self.crawl_max_steer, min(self.crawl_max_steer, self.last_steer)))
                if not self.crawling:
                    self.crawling = True
                    self.get_logger().warn(f'lane lost: crawl {self.crawl_speed:.2f} m/s, steer {self.last_steer:+.2f} for {self.crawl_m:.2f} m')
                return
        if no_image or stale:
            self.publish(0.0, 0.0)
            if not self.stopped:
                self.stats['stops'] += 1; self.stopped = True
                self.get_logger().warn('STOP: ' + ('no image' if no_image else 'no valid lane target'))

    def report(self):
        st = self.stats
        if st['frames'] == 0:
            self.get_logger().info('no images yet'); return
        pr = np.array(st['proc']); e2e = np.array(st['e2e'])
        self.get_logger().info(
            f"frames {st['frames']} ok {st['ok']} | proc ms mean {pr.mean():.1f} p95 {np.percentile(pr, 95):.1f} max {pr.max():.1f}"
            + (f" | stamp->decision ms mean {e2e.mean():.1f} p95 {np.percentile(e2e, 95):.1f}" if len(e2e) else '')
            + f" | radius {st['radii']} | rejected {st['reasons']} | stops {st['stops']} | dark retry used {self.labeler.used} | side flips held {self.labeler.flips_fixed}")
        self.stats = dict(frames=0, ok=0, proc=[], e2e=[], radii={}, reasons={}, stops=st['stops'])

def main():
    rclpy.init(); node = CameraLaneFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(3): node.publish(0.0, 0.0); time.sleep(0.02)
        except Exception:
            pass
        node.destroy_node(); rclpy.try_shutdown()

if __name__ == '__main__':
    main()
