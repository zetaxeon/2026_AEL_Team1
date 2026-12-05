"""ROS API doubles only; these tests do not claim a live ROS build or run."""
import importlib
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch
import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/gap_follow'))
PARAMS=yaml.safe_load((ROOT/'team1_bringup/config/multistage_drive.yaml').read_text())['/corner_trial/multistage_trial']['ros__parameters']

class Message:
    def __init__(self):
        self.header=types.SimpleNamespace(stamp=None,frame_id='')
        self.drive=types.SimpleNamespace(steering_angle=0.,speed=0.)
        self.data=''

class FakeNode:
    def __init__(self,*args):self.params={};self.subscriptions={};self.callbacks=[];self.publisher_topics=[]
    def declare_parameter(self,name,value):self.params[name]=PARAMS.get(name,value)
    def get_parameter(self,name):return types.SimpleNamespace(value=self.params[name])
    def create_publisher(self,*args):
        self.publisher_topics.append(args[1])
        p=types.SimpleNamespace(messages=[]);p.publish=p.messages.append;return p
    def create_subscription(self,kind,topic,callback,qos):self.subscriptions[topic]=callback
    def create_timer(self,*args):pass
    def add_on_set_parameters_callback(self,cb):self.callbacks.append(cb)
    def get_clock(self):return types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=1_000_000_000,to_msg=lambda:None))
    def get_logger(self):return types.SimpleNamespace(info=lambda msg:None)

def module(name,**members):
    out=types.ModuleType(name)
    for key,value in members.items():setattr(out,key,value)
    return out

class NodeContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        stubs={'rclpy':module('rclpy'), 'rclpy.node':module('rclpy.node',Node=FakeNode),
            'rclpy.qos':module('rclpy.qos',qos_profile_sensor_data=object())}
        for package,names in [('rcl_interfaces',['SetParametersResult']),('sensor_msgs',['LaserScan','Joy']),
            ('nav_msgs',['Odometry']),('std_msgs',['Float64','String']),('ackermann_msgs',['AckermannDriveStamped'])]:
            stubs[package]=module(package)
            members={name:(types.SimpleNamespace if name=='SetParametersResult' else Message) for name in names}
            stubs[package+'.msg']=module(package+'.msg',**members)
        cls.patch=patch.dict(sys.modules,stubs);cls.patch.start()
        cls.implementation=importlib.import_module('gap_follow.multistage_node')

    @classmethod
    def tearDownClass(cls):cls.patch.stop()

    def setUp(self):self.node=self.implementation.MultistageNode()

    def test_topics_and_selected_settings(self):
        self.assertEqual(set(self.node.subscriptions),{'/scan','/joy','/odom','/commands/servo/position'})
        self.assertEqual(self.node.runtime.cfg.max_steer_rate_deg,110.)
        self.assertEqual(self.node.runtime.cfg.max_steering_angle_deg,20.)
        self.assertEqual(self.node.runtime.options.braking_deceleration,1.5)
        self.assertEqual(self.node.runtime.settings.autonomy_speed_cap,1.)
        self.assertIn('~/multistage_status',self.node.publisher_topics)

    def test_invalid_parameter_change_keeps_old_runtime(self):
        previous=self.node.runtime
        result=self.node._on_parameters([types.SimpleNamespace(name='autonomy_speed_cap',value=4.)])
        self.assertFalse(result.successful);self.assertIs(self.node.runtime,previous)

    def test_valid_parameter_change_stops_and_requires_rearming(self):
        self.node.runtime.release_seen=True
        result=self.node._on_parameters([types.SimpleNamespace(name='autonomy_speed_cap',value=.8)])
        self.assertTrue(result.successful);self.assertFalse(self.node.runtime.release_seen)
        self.assertEqual(self.node.publisher.messages[-1].drive.speed,0.)

    def test_missing_feedback_scan_publishes_zero(self):
        scan=types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=1,nanosec=0)),
            ranges=[4.]*541,angle_min=-2.35,angle_increment=.0087,range_min=.15,range_max=5.)
        self.node._scan(scan)
        self.assertEqual(self.node.publisher.messages[-1].drive.speed,0.)

    def test_parameter_topic_change_requires_restart(self):
        result=self.node._on_parameters([types.SimpleNamespace(name='scan_topic',value='/other')])
        self.assertFalse(result.successful)

    def test_old_scan_transport_timestamp_stops(self):
        scan=types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=0,nanosec=0)))
        self.node._scan(scan)
        self.assertEqual(self.node.publisher.messages[-1].drive.speed,0.)
        self.assertIn('scan_transport_stale',self.node.status_pub.messages[-1].data)


if __name__=='__main__':unittest.main()
