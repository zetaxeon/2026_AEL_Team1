#!/usr/bin/env python3
"""Joystick-only output with bounded commands and stale-input stop."""
import json
import math
import os
from pathlib import Path
import time

MAX_FORWARD = 10.0 / 3.6
MAX_REVERSE = 1.0
MAX_STEER = math.radians(20)
TIMEOUT = .3


def guarded_command(pressed, joy_age, command_age, speed, steer):
    if (not pressed or not 0 <= joy_age < TIMEOUT or not 0 <= command_age < TIMEOUT
            or not math.isfinite(speed) or not math.isfinite(steer)):
        return 0., 0.
    return max(-MAX_REVERSE, min(MAX_FORWARD, speed)), max(-MAX_STEER, min(MAX_STEER, steer))


def main():
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('--allow-autonomy',action='store_true');args=parser.parse_args()
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Joy
    from ackermann_msgs.msg import AckermannDriveStamped

    class ManualGuard(Node):
        def __init__(self):
            super().__init__('manual_drive_guard')
            self.joy_time = self.command_time = -math.inf
            self.pressed = False
            self.release_seen = False
            self.was_pressed = False
            self.speed = self.steer = 0.
            self.last_report = -math.inf
            self.pub = self.create_publisher(AckermannDriveStamped, '/teleop', 10)
            self.create_subscription(Joy, '/joy', self.on_joy, qos_profile_sensor_data)
            self.create_timer(.02, self.tick)
            self.get_logger().info('Manual only: LB[4], forward 2.778m/s, reverse 1.0m/s, steering +/-20deg')

        def on_joy(self, msg):
            self.joy_time = time.monotonic()
            self.command_time = self.joy_time
            valid = len(msg.buttons) > 4 and len(msg.axes) > 3
            pressed = valid and bool(msg.buttons[4])
            if valid and not pressed:
                self.release_seen = True
            self.pressed = self.release_seen and pressed
            self.speed = msg.axes[1] * MAX_FORWARD if valid else 0.
            self.steer = msg.axes[3] * MAX_STEER if valid else 0.
            if not self.pressed:
                self.tick()

        def tick(self):
            now = time.monotonic()
            speed, steer = guarded_command(self.pressed, now-self.joy_time, now-self.command_time,
                                           self.speed, self.steer)
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.drive.speed, msg.drive.steering_angle = speed, steer
            if not args.allow_autonomy or self.pressed or self.was_pressed:
                self.pub.publish(msg)
            self.was_pressed = self.pressed
            if now-self.last_report >= 1:
                record = dict(t=now, lb=self.pressed, speed=speed, steering_deg=math.degrees(steer),
                              joy_age=now-self.joy_time if math.isfinite(self.joy_time) else None,
                              command_age=now-self.command_time if math.isfinite(self.command_time) else None)
                p = Path(__file__).resolve().parent/'validation/manual_guard_status.json'
                temp = p.with_suffix('.tmp')
                temp.write_text(json.dumps(record)+'\n')
                os.replace(temp,p)
                self.last_report=now

    rclpy.init()
    node=ManualGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
