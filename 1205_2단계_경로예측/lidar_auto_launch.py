from pathlib import Path
import importlib.util
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    root=Path(__file__).resolve().parent
    cfg=root/'team1_bringup/config'
    spec=importlib.util.spec_from_file_location('multistage_manual_launch',root/'manual_launch.py')
    manual=importlib.util.module_from_spec(spec);spec.loader.exec_module(manual)
    description=manual.generate_launch_description()
    description.add_action(DeclareLaunchArgument('profile',default_value='first_drive',choices=['first_drive','benchmark']))

    def setup(context):
        profile=LaunchConfiguration('profile').perform(context)
        overrides={'autonomy_speed_cap':3.5,'corner_speed_cap':1.8} if profile=='benchmark' else {}
        return [
            Node(package='ydlidar_ros2_driver',executable='ydlidar_ros2_driver_node',name='ydlidar_ros2_driver_node',
                namespace='corner_trial',parameters=[str(cfg/'corner_lidar.yaml')],remappings=[('scan','/scan')],output='screen'),
            Node(package='gap_follow',executable='multistage_node',name='multistage_trial',namespace='corner_trial',
                parameters=[str(cfg/'multistage_drive.yaml'),overrides],output='screen'),
            ExecuteProcess(cmd=['python3',str(root/'trial_deadman_gate.py'),'--ros-args','--params-file',str(cfg/(profile+'_deadman.yaml'))],output='screen'),
            ExecuteProcess(cmd=['python3',str(root/'record_drive.py')],respawn=True,respawn_delay=3.,output='screen')]

    description.add_action(OpaqueFunction(function=setup))
    return description
