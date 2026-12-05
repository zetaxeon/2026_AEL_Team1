from pathlib import Path
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    root=Path(__file__).resolve().parent
    cfg=root/'team1_bringup/config'
    joy=str(cfg/'manual_10kph_joy.yaml')
    vesc=str(cfg/'manual_10kph_vesc.yaml')
    mixed=os.environ.get('AEL_DRIVE_MODE')=='lidar_auto'
    mux=str(cfg/('lidar_auto_mux.yaml' if mixed else 'manual_10kph_mux.yaml'))
    return LaunchDescription([
        Node(package='joy',executable='joy_node',name='joy',parameters=[joy],output='screen'),
        ExecuteProcess(cmd=['/usr/bin/python3',str(root/'manual_drive_guard.py')]+(['--allow-autonomy'] if mixed else []),output='screen'),
        Node(package='ackermann_mux',executable='ackermann_mux',name='ackermann_mux',parameters=[mux],
             remappings=[('ackermann_cmd_out','/manual_trial/ackermann'),
                          ('ackermann_cmd','/manual_trial/ackermann')],output='screen'),
        Node(package='vesc_ackermann',executable='ackermann_to_vesc_node',name='ackermann_to_vesc_node',
             parameters=[vesc],remappings=[('ackermann_cmd','/manual_trial/ackermann'),
                                          ('ackermann_drive','/manual_trial/ackermann')],output='screen'),
        Node(package='vesc_ackermann',executable='vesc_to_odom_node',name='vesc_to_odom_node',parameters=[vesc],output='screen'),
        Node(package='vesc_driver',executable='vesc_driver_node',name='vesc_driver_node',parameters=[vesc],output='screen'),
    ])
