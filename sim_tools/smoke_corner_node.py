#!/usr/bin/env python3
"""Isolated ROS integration check for the installed corner-entry node.

Run after sourcing ROS Humble and this workspace's install/setup.bash.
Publishes only in a dedicated localhost ROS domain; no vehicle stack is used.
"""
import json
import os
from pathlib import Path
import sys
import time
os.environ['ROS_DOMAIN_ID']='91'
os.environ['ROS_LOCALHOST_ONLY']='1'
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from gap_follow.gap_follow_node import GapFollow
sys.path.insert(0,str(Path(__file__).resolve().parent))
from eval_corner_entry import corridor,raycast


def main():
    root=Path(__file__).resolve().parents[1]
    rclpy.init(args=['--ros-args','--params-file',str(root/'team1_bringup/config/params.yaml'),
                     '-r','/scan:=/corner_smoke/scan','-r','/drive:=/corner_smoke/drive'])
    node=GapFollow()
    peer=Node('corner_smoke_peer')
    pub=peer.create_publisher(LaserScan,'/corner_smoke/scan',qos_profile_sensor_data)
    received=[]
    peer.create_subscription(AckermannDriveStamped,'/corner_smoke/drive',received.append,10)
    executor=SingleThreadedExecutor();executor.add_node(node);executor.add_node(peer)
    angles=np.linspace(-2.35,2.35,1080)
    def deliver(ranges,count):
        for _ in range(count):
            scan=LaserScan();scan.header.stamp=peer.get_clock().now().to_msg();scan.header.frame_id='laser_frame'
            scan.angle_min=float(angles[0]);scan.angle_max=float(angles[-1]);scan.angle_increment=float(angles[1]-angles[0])
            scan.range_min=.15;scan.range_max=30.0;scan.ranges=np.asarray(ranges,dtype=float).tolist()
            old=len(received);pub.publish(scan)
            deadline=time.monotonic()+1
            while len(received)==old and time.monotonic()<deadline:executor.spin_once(timeout_sec=.02)
            time.sleep(.05)
        assert received,'No drive messages received'
        return received[-1]
    try:
        deadline=time.monotonic()+2
        while pub.get_subscription_count()==0 and time.monotonic()<deadline:executor.spin_once(timeout_sec=.02)
        scan=raycast(corridor(.8,.8,1),[1.9,0,0],angles,node.cfg.lidar_offset_x)
        drive=deliver(scan,8)
        assert node.cfg.corner_entry_speed==.35 and node.cfg.corner_speed==1.0
        assert node.cfg.max_steering_angle_deg==18.0
        assert node.controller.phase=='PREPARE'
        assert drive.drive.steering_angle<0
        assert 0<drive.drive.speed<=.35
        prep=dict(phase=node.controller.phase,steer_deg=float(np.rad2deg(drive.drive.steering_angle)),speed=drive.drive.speed)
        drive=deliver(np.zeros(1080),3)
        assert drive.drive.speed==0
        result=dict(domain=91,localhost_only=True,preparation=prep,invalid_scan_speed=drive.drive.speed,
                    corner_entry_speed=node.cfg.corner_entry_speed,legacy_corner_speed=node.cfg.corner_speed,
                    steering_limit_deg=node.cfg.max_steering_angle_deg,passed=True)
        out=root/'validation/ros_corner_smoke.json';out.parent.mkdir(exist_ok=True);out.write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result))
    finally:
        executor.shutdown();peer.destroy_node();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
