"""실측 bag 재생으로 gap_follow 시험 (차 안 움직임). bag 이 생기면 사용.

  ros2 launch team1_bringup bag_replay_launch.py bag:=~/bags/duct_0
  ros2 launch team1_bringup bag_replay_launch.py bag:=~/bags/duct_0 preset:=gap_fast rate:=0.5 rviz:=false

- bag 의 /scan 을 그대로 입력. 출력은 /drive_bag_test 로 보내서 실차/시뮬 /drive 와 섞이지 않게 함
- debug:=true 로 /gap/* 발행, RViz 는 gap_debug.rviz 를 Fixed Frame = laser_frame(실차 LiDAR frame)으로 띄움
- use_sim_time + bag --clock 으로 조향 변화량 제한의 dt 가 bag 시간 기준
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node


def _setup(context):
    lc = context.launch_configurations
    share = get_package_share_directory('team1_bringup')
    params = [os.path.join(share, 'config', 'params.yaml')]
    if lc['preset']:
        params.append(os.path.join(share, 'config', lc['preset'] + '.yaml'))
    params.append({'debug': True, 'use_sim_time': True, 'drive_topic': '/drive_bag_test'})
    acts = [
        ExecuteProcess(cmd=['ros2', 'bag', 'play', os.path.expanduser(lc['bag']), '--clock',
                            '-r', lc['rate']] + (['-l'] if lc['loop'].lower() == 'true' else []),
                       output='screen'),
        Node(package='gap_follow', executable='gap_follow_node', name='gap_follow',
             parameters=params, output='screen'),
    ]
    if lc['rviz'].lower() == 'true':
        acts.append(Node(package='rviz2', executable='rviz2', name='rviz',
                         arguments=['-d', os.path.join(share, 'rviz', 'gap_debug.rviz'),
                                    '-f', lc['frame']],
                         parameters=[{'use_sim_time': True}]))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='ros2 bag 디렉터리'),
        DeclareLaunchArgument('preset', default_value='gap_safe'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('loop', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('frame', default_value='laser_frame'),
        OpaqueFunction(function=_setup),
    ])
