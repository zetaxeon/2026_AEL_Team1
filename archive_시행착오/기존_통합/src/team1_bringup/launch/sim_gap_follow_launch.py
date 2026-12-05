"""시뮬(f1tenth_gym_ros) 단독 시험용 — gap_follow 가 /drive 를 바로 발행 (리매핑 없음).

시뮬은 다른 터미널에서 먼저:
  ros2 launch f1tenth_gym_ros gym_bridge_launch.py

  ros2 launch team1_bringup sim_gap_follow_launch.py
  ros2 launch team1_bringup sim_gap_follow_launch.py overrides:=/path/override.yaml

overrides 는 params.yaml 위에 덮어쓸 yaml (예: 스위치 조합, 시뮬용 max_speed).
형식은 params.yaml 과 같음 (gap_follow: ros__parameters: ...).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _node(context):
    params = [os.path.join(get_package_share_directory('team1_bringup'),
                           'config', 'params.yaml')]
    extra = context.launch_configurations.get('overrides', '')
    if extra:
        params.append(extra)
    return [Node(package='gap_follow', executable='gap_follow_node',
                 name='gap_follow', parameters=params, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('overrides', default_value='',
                              description='params.yaml 위에 덮어쓸 yaml 경로 (선택)'),
        OpaqueFunction(function=_node),
    ])
