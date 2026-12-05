"""LiDAR-only multistage field trial with odometry/servo-command estimates."""
from dataclasses import asdict, fields
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import LaserScan, Joy
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, String
from ackermann_msgs.msg import AckermannDriveStamped
from .core import GapFollowConfig
from .trajectory_multistage import MultiStageOptions
from .field_runtime import FieldRuntime, FieldSettings


class MultistageNode(Node):
    def __init__(self):
        super().__init__('multistage_trial')
        self.cfg_names={f.name for f in fields(GapFollowConfig)}
        self.option_names={f.name for f in fields(MultiStageOptions)}
        self.setting_names={f.name for f in fields(FieldSettings)}
        for k,v in asdict(GapFollowConfig()).items():self.declare_parameter(k,v)
        for k,v in asdict(MultiStageOptions(braking_deceleration=1.5)).items():self.declare_parameter('guard_'+k,v)
        for k,v in asdict(FieldSettings()).items():self.declare_parameter(k,v)
        for k,v in dict(scan_topic='/scan',drive_topic='/drive_auto',odom_topic='/odom',
                        servo_topic='/commands/servo/position').items():self.declare_parameter(k,v)
        self.runtime=self._make_runtime({})
        self.publisher=self.create_publisher(AckermannDriveStamped,self.get_parameter('drive_topic').value,10)
        self.status_pub=self.create_publisher(String,'~/multistage_status',10)
        self.add_on_set_parameters_callback(self._on_parameters)
        self.create_subscription(LaserScan,self.get_parameter('scan_topic').value,self._scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,self.get_parameter('odom_topic').value,
            lambda m:self.runtime.update_odom(float(m.twist.twist.linear.x),time.monotonic()),qos_profile_sensor_data)
        self.create_subscription(Float64,self.get_parameter('servo_topic').value,
            lambda m:self.runtime.update_servo(float(m.data),time.monotonic()),qos_profile_sensor_data)
        self.create_subscription(Joy,'/joy',self._joy,qos_profile_sensor_data)
        self.create_timer(.05,self._watchdog)
        self.get_logger().info('Multistage trial: RB autonomy, LB manual; fresh scan/odom/servo-command required. Servo is an estimate, not wheel-angle sensing.')

    def _make_runtime(self, changes):
        def value(name):return changes.get(name,self.get_parameter(name).value)
        cfg=GapFollowConfig.from_dict({k:value(k) for k in self.cfg_names}).validate()
        options=MultiStageOptions(**{k:value('guard_'+k) for k in self.option_names})
        settings=FieldSettings(**{k:value(k) for k in self.setting_names}).validate()
        return FieldRuntime(cfg,options,settings)

    def _on_parameters(self, parameters):
        changes={p.name:p.value for p in parameters}
        if any(k.endswith('_topic') for k in changes):
            return SetParametersResult(successful=False,reason='Topic changes require restart')
        try:new=self._make_runtime(changes)
        except (ValueError,TypeError) as error:return SetParametersResult(successful=False,reason=str(error))
        self.runtime=new
        self._publish((0.,0.,{'status':'parameters_changed_release_RB_to_rearm'}))
        return SetParametersResult(successful=True)

    def _publish(self, result):
        steer,speed,status=result
        out=AckermannDriveStamped();out.header.stamp=self.get_clock().now().to_msg();out.header.frame_id='base_link'
        out.drive.steering_angle=float(steer);out.drive.speed=float(speed);self.publisher.publish(out)
        status=dict(status,steering_command=float(steer),speed_command=float(speed))
        msg=String();msg.data=json.dumps(status,allow_nan=False);self.status_pub.publish(msg)

    def _joy(self, message):
        now=time.monotonic();self.runtime.update_joy(message.buttons,now)
        stop=self.runtime.watchdog(now)
        if stop is not None:self._publish(stop)

    def _watchdog(self):
        stop=self.runtime.watchdog(time.monotonic())
        if stop is not None:self._publish(stop)

    def _scan(self, scan):
        stamp=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
        age=self.get_clock().now().nanoseconds*1e-9-stamp
        if not math.isfinite(age) or not -.05 <= age <= self.runtime.settings.scan_timeout:
            self._publish(self.runtime.stop('scan_transport_stale'))
            return
        self._publish(self.runtime.process(scan.ranges,scan.angle_min,scan.angle_increment,stamp,time.monotonic(),scan.range_min,scan.range_max))


def main(args=None):
    rclpy.init(args=args);node=MultistageNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():node._publish(node.runtime.stop('shutdown'))
        node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
