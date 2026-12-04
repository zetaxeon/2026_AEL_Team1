from pathlib import Path
import importlib.util
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    root=Path(__file__).resolve().parent
    cfg=root/'team1_bringup/config'
    spec=importlib.util.spec_from_file_location('manual_trial_launch',root/'manual_launch.py')
    base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)
    ld=base.generate_launch_description()
    ld.add_action(Node(package='ydlidar_ros2_driver',executable='ydlidar_ros2_driver_node',
                       name='ydlidar_ros2_driver_node',namespace='corner_trial',
                       parameters=[str(cfg/'corner_lidar.yaml')],remappings=[('scan','/scan')],output='screen'))
    ld.add_action(Node(package='gap_follow',executable='gap_follow_node',name='gap_follow',namespace='corner_trial',
                       parameters=[str(cfg/'corner_drive.yaml')],output='screen'))
    ld.add_action(ExecuteProcess(cmd=['python3', str(root / 'trial_deadman_gate.py'),
                                   '--ros-args', '--params-file', str(cfg/'corner_deadman.yaml')],
                               output='screen'))
    recorder = ExecuteProcess(cmd=['python3', str(root / 'record_drive.py')],
                              respawn=True, respawn_delay=3.0, output='screen')
    ld.add_action(recorder)
    return ld
