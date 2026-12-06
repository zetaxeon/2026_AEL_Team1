#!/usr/bin/env python3
"""Lightweight read-only real-time ROS2 monitor for team1_integrated."""
import json, math
from datetime import datetime
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import String, Float64
from vesc_msgs.msg import VescStateStamped

def ts():
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]

class LiveMonitor(Node):
    def __init__(self):
        super().__init__("team1_live_monitor")
        self.mode = "?"
        self.score = {}
        self.cam_st = "?"
        self.drv_v = 0.0; self.drv_d = 0.0
        self.auto_v = 0.0; self.auto_d = 0.0
        self.l_v = 0.0; self.l_d = 0.0
        self.v_v = 0.0; self.v_d = 0.0
        self.cmd_e = 0.0; self.prev_cmd_e = 0.0
        self.act_e = 0.0
        self.alert_triggered = False

        self.create_subscription(String, "/mode", self._on_mode, 10)
        self.create_subscription(String, "/mode_score", self._on_score, 10)
        self.create_subscription(String, "/camera_lane/status", self._on_cam, 10)
        self.create_subscription(AckermannDriveStamped, "/drive", self._on_drv, 10)
        self.create_subscription(AckermannDriveStamped, "/drive_auto", self._on_auto, 10)
        self.create_subscription(AckermannDriveStamped, "/drive_lidar", self._on_l, 10)
        self.create_subscription(AckermannDriveStamped, "/drive_vision", self._on_v, 10)
        self.create_subscription(Float64, "/commands/motor/speed", self._on_cmd_e, 10)
        self.create_subscription(VescStateStamped, "/sensors/core", self._on_vesc, qos_profile_sensor_data)
        print("[MONITOR READY] watching /mode, /drive, /commands/motor/speed, /sensors/core ...", flush=True)

    def _sc_str(self):
        sc = self.score
        return f"L={sc.get('left')} R={sc.get('right')} fL={sc.get('fwd_left')} fR={sc.get('fwd_right')}"

    def _on_mode(self, m):
        if self.mode != "?" and m.data != self.mode:
            print(
                f"[{ts()}] SWITCH {self.mode} -> {m.data} | "
                f"drv=({self.drv_d:+.1f}°, {self.drv_v:.2f}) L=({self.l_d:+.1f}°, {self.l_v:.2f}) V=({self.v_d:+.1f}°, {self.v_v:.2f}) "
                f"cmdE={self.cmd_e:+.0f} actE={self.act_e:+.0f} cam={self.cam_st} {self._sc_str()}",
                flush=True,
            )
        self.mode = m.data

    def _on_score(self, m):
        try: self.score = json.loads(m.data)
        except Exception: pass

    def _on_cam(self, m):
        if m.data != self.cam_st and self.mode == "VISION" and self.drv_v > 0.1 and m.data == "lost":
            print(f"[{ts()}] CAM_LOST in VISION | drv=({self.drv_d:+.1f}°, {self.drv_v:.2f}) cmdE={self.cmd_e:+.0f} actE={self.act_e:+.0f}", flush=True)
        self.cam_st = m.data

    def _on_drv(self, m):
        self.drv_v = m.drive.speed; self.drv_d = math.degrees(m.drive.steering_angle)

    def _on_auto(self, m):
        self.auto_v = m.drive.speed; self.auto_d = math.degrees(m.drive.steering_angle)

    def _on_l(self, m):
        self.l_v = m.drive.speed; self.l_d = math.degrees(m.drive.steering_angle)

    def _on_v(self, m):
        self.v_v = m.drive.speed; self.v_d = math.degrees(m.drive.steering_angle)

    def _on_vesc(self, m):
        self.act_e = m.state.speed

    def _on_cmd_e(self, m):
        e = m.data
        if self.prev_cmd_e > 1000.0 and e <= 100.0 and self.auto_v <= 0.05:
            print(
                f"[{ts()}] *** AUTO_STOP ALERT *** mode={self.mode} cmdE: {self.prev_cmd_e:+.0f} -> {e:+.0f} (actE={self.act_e:+.0f}) | "
                f"auto={self.auto_v:.2f} drv={self.drv_v:.2f} L={self.l_v:.2f}({self.l_d:+.1f}°) V={self.v_v:.2f}({self.v_d:+.1f}°) "
                f"cam={self.cam_st} {self._sc_str()}",
                flush=True,
            )
            self.alert_triggered = True
        self.prev_cmd_e = e
        self.cmd_e = e

def main():
    rclpy.init()
    node = LiveMonitor()
    try:
        while rclpy.ok() and not node.alert_triggered:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == "__main__":
    main()
