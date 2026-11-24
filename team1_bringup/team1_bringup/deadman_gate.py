"""deadman_gate — 조이스틱 버튼(기본 RB)을 누르고 있을 때만 자율주행 명령을 mux 로 넘김.

입력 : in_topic (기본 /drive_auto, AckermannDriveStamped) ← gap_follow 또는 mode_manager 출력
       /joy (sensor_msgs/Joy)
출력 : out_topic (기본 /drive) → f1tenth_stack ackermann_mux 의 navigation 입력 (우선순위 10)

rate Hz 로 계속 발행: 통과면 마지막 명령, 아니면 정지(속도 0·조향 0).
→ 버튼을 떼거나, joy 가 끊기거나(joy_timeout), 명령이 끊기면(cmd_timeout) 정지.
사람 조종(LB, /teleop 우선순위 100)은 이 노드와 상관없이 항상 우선.

  ros2 run team1_bringup deadman_gate --ros-args -p button:=5
"""

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy

from team1_bringup.deadman_logic import button_pressed, decide


class DeadmanGate(Node):
    def __init__(self):
        super().__init__('deadman_gate')
        p = self.declare_parameter
        p('button', 5)              # RB (Logitech F710/XBOX 배치 기준). TODO 현장: `ros2 topic echo /joy --field buttons`
        p('in_topic', '/drive_auto')
        p('out_topic', '/drive')
        p('joy_timeout', 0.3)       # [s] joy autorepeat 20 Hz 라 누르고 있으면 계속 옴 (6개분 여유)
        p('cmd_timeout', 0.3)       # [s]
        p('rate', 50.0)             # [Hz]
        g = lambda n: self.get_parameter(n).value
        self.button = int(g('button'))
        self.joy_timeout = float(g('joy_timeout'))
        self.cmd_timeout = float(g('cmd_timeout'))

        self.joy_time = None
        self.pressed = False
        self.cmd = None
        self.cmd_time = None
        self.last_reason = None

        self.pub = self.create_publisher(AckermannDriveStamped, g('out_topic'), 10)
        self.create_subscription(Joy, '/joy', self._on_joy, 10)
        self.create_subscription(AckermannDriveStamped, g('in_topic'), self._on_cmd, 10)
        self.create_timer(1.0 / float(g('rate')), self._tick)
        self.get_logger().info(
            f"deadman_gate: buttons[{self.button}] 누르는 동안만 {g('in_topic')} → {g('out_topic')}, "
            f"떼면 정지 (joy_timeout {self.joy_timeout}s, cmd_timeout {self.cmd_timeout}s)")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_joy(self, msg):
        self.joy_time = self._now()
        self.pressed = button_pressed(msg.buttons, self.button)

    def _on_cmd(self, msg):
        self.cmd = msg
        self.cmd_time = self._now()

    def _tick(self):
        ok, reason = decide(self._now(), self.joy_time, self.pressed, self.cmd_time,
                            self.joy_timeout, self.cmd_timeout)
        out = AckermannDriveStamped()
        if ok:
            out.drive = self.cmd.drive
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        self.pub.publish(out)
        if reason != self.last_reason:
            # rclpy 는 같은 호출 위치에서 로그 수준을 바꾸면 ValueError → info/warn 을 다른 줄에서 호출
            if ok:
                self.get_logger().info('통과 (자율주행)')
            else:
                self.get_logger().warn(f'정지: {reason}')
            self.last_reason = reason


def main(args=None):
    rclpy.init(args=args)
    node = DeadmanGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
