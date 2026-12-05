"""lane_follow_node — 구간1 (카메라 차선 추종)

입력 : /flir_camera/image_raw (sensor_msgs/Image, bayer_rggb8)
출력 : /drive_vision (AckermannDriveStamped) → mode_manager

파이프라인 (IRCV 3주차 ipm_waypoint_dataset.ipynb 로직을 실시간화):
  1. Bayer → BGR      : bayer_rggb8은 OpenCV에서 COLOR_BayerBG2BGR (RG 쓰면 노랑이 하늘색)
  2. 왜곡 보정         : ost.yaml의 K, D                         ← TODO
  3. HSV 노란색 마스크 : (18,50,120)–(36,255,255), 지평선 아래만   ← 구현됨(기본값)
  4. BEV (LUT+remap)   : 추정한 pitch·높이로 미리 만든 맵          ← TODO
  5. 차선 → 중심선 → look-ahead 거리의 waypoint (x, y) [m]       ← TODO (find_waypoint)
  6. pure pursuit → /drive_vision                                ← 구현됨
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ackermann_msgs.msg import AckermannDriveStamped
from cv_bridge import CvBridge

from lane_follow.pure_pursuit import pure_pursuit_steer, speed_from_steer


class LaneFollow(Node):
    def __init__(self):
        super().__init__('lane_follow')
        p = self.declare_parameter
        p('image_topic', '/flir_camera/image_raw')
        p('resize_scale', 0.5)            # 1920x1200 그대로는 Jetson에서 무거움
        p('hsv_low', [18, 50, 120])
        p('hsv_high', [36, 255, 255])
        p('horizon_row_ratio', 0.45)      # 이 비율 위쪽 행은 버림 (지평선+여유) ← 실측 후 수정
        p('lookahead', 1.0)               # [m]
        p('wheelbase', 0.33)              # [m] Traxxas Slash 4x4 / f1tenth_gym 기본값 근처
        p('max_steer', 0.36)              # [rad]
        p('v_max', 1.5)                   # [m/s] 처음엔 낮게!
        p('v_min', 0.8)
        p('debug_image', True)            # /lane_follow/debug 로 마스크 발행

        g = lambda n: self.get_parameter(n).value
        self.scale = g('resize_scale')
        self.hsv_low = np.array(g('hsv_low'), dtype=np.uint8)
        self.hsv_high = np.array(g('hsv_high'), dtype=np.uint8)
        self.horizon_ratio = g('horizon_row_ratio')
        self.lookahead = g('lookahead')
        self.wheelbase = g('wheelbase')
        self.max_steer = g('max_steer')
        self.v_max = g('v_max')
        self.v_min = g('v_min')
        self.debug = g('debug_image')

        self.bridge = CvBridge()
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive_vision', 10)
        self.dbg_pub = self.create_publisher(Image, '/lane_follow/debug', 1)
        self.create_subscription(Image, g('image_topic'), self._on_image,
                                 qos_profile_sensor_data)
        self.get_logger().info('lane_follow 시작')

    # ---------- 영상 처리 ----------
    def to_bgr(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        if msg.encoding == 'bayer_rggb8':
            img = cv2.cvtColor(img, cv2.COLOR_BayerBG2BGR)
        elif msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        if self.scale != 1.0:
            img = cv2.resize(img, None, fx=self.scale, fy=self.scale,
                             interpolation=cv2.INTER_AREA)
        return img

    def yellow_mask(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_low, self.hsv_high)
        mask[: int(mask.shape[0] * self.horizon_ratio), :] = 0
        return mask

    def find_waypoint(self, mask):
        """TODO: 마스크 → BEV → 좌/우 차선 → 중심선 → lookahead 거리의 (x, y) [m].

        IRCV 3주차 노트북 6.1~6.3 로직을 옮기면 됨.
        - 두 차선: 서로 가장 가까운 점 쌍의 중점
        - 한 차선: 법선 방향으로 차선폭/2 평행이동
        차선을 못 찾으면 None → 명령을 안 보내고, mode_manager가 timeout으로 정지시킴.
        """
        return None

    # ---------- 콜백 ----------
    def _on_image(self, msg):
        bgr = self.to_bgr(msg)
        mask = self.yellow_mask(bgr)

        if self.debug:
            self.dbg_pub.publish(self.bridge.cv2_to_imgmsg(mask, encoding='mono8'))

        wp = self.find_waypoint(mask)
        if wp is None:
            return

        steer = pure_pursuit_steer(wp[0], wp[1], self.wheelbase, self.max_steer)
        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.drive.steering_angle = float(steer)
        cmd.drive.speed = float(speed_from_steer(steer, self.v_max, self.v_min,
                                                 self.max_steer))
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LaneFollow()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
