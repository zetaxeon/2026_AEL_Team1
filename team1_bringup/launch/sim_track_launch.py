"""시뮬 일괄 실행: f1tenth_gym_ros 브리지(맵·출발 자세 지정) + gap_follow (+ rviz).

f1tenth_gym_ros 의 config/sim.yaml 을 기본으로 쓰고 map_path / 출발 자세만 덮어쓴다.
rviz 는 VS Code(snap) 터미널에서 죽으므로 일반 터미널에서 실행할 것.

  ros2 launch team1_bringup sim_track_launch.py                                   # levine_closed
  ros2 launch team1_bringup sim_track_launch.py map:=track_w1.0 sx:=0.0 sy:=0.0 stheta:=0.0
  ros2 launch team1_bringup sim_track_launch.py rviz:=false gap_follow:=false
  ros2 launch team1_bringup sim_track_launch.py overrides:=/path/override.yaml
  ros2 launch team1_bringup sim_track_launch.py preset:=gap_fast debug:=true rviz_config:=<rviz 파일>

map: team1_bringup/maps/ 안의 이름(확장자 없이) 또는 확장자 없는 절대경로.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command
from launch_ros.actions import Node


def _setup(context):
    lc = context.launch_configurations
    gym_share = get_package_share_directory('f1tenth_gym_ros')
    team_share = get_package_share_directory('team1_bringup')

    m = lc['map']
    map_path = m if os.path.isabs(m) else os.path.join(team_share, 'maps', m)
    bridge_over = {
        'map_path': map_path,
        'map_img_ext': '.png',
        'sx': float(lc['sx']), 'sy': float(lc['sy']), 'stheta': float(lc['stheta']),
        'num_agent': 1,
        'scan_distance_to_base_link': 0.29,   # 실측 뒷축→LiDAR (11/19). rviz 차 모델(xacro)은 0.275 그대로
        'kb_teleop': False,
    }
    actions = [
        Node(package='f1tenth_gym_ros', executable='gym_bridge', name='bridge',
             parameters=[os.path.join(gym_share, 'config', 'sim.yaml'), bridge_over]),
        Node(package='nav2_map_server', executable='map_server',
             parameters=[{'yaml_filename': map_path + '.yaml'}, {'topic': 'map'},
                         {'frame_id': 'map'}, {'use_sim_time': True}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization',
             parameters=[{'use_sim_time': True}, {'autostart': True},
                         {'node_names': ['map_server']}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='ego_robot_state_publisher',
             parameters=[{'robot_description': Command(
                 ['xacro ', os.path.join(gym_share, 'launch', 'ego_racecar.xacro')])}],
             remappings=[('/robot_description', 'ego_robot_description')]),
    ]
    if lc['rviz'].lower() == 'true':
        rviz_cfg = lc['rviz_config'] or os.path.join(gym_share, 'launch', 'gym_bridge.rviz')
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz',
                            arguments=['-d', rviz_cfg]))
    if lc['gap_follow'].lower() == 'true':
        params = [os.path.join(team_share, 'config', 'params.yaml')]
        if lc['preset']:
            params.append(os.path.join(team_share, 'config', lc['preset'] + '.yaml'))
        if lc['overrides']:
            params.append(lc['overrides'])
        params.append({'debug': lc['debug'].lower() == 'true'})
        actions.append(Node(package='gap_follow', executable='gap_follow_node',
                            name='gap_follow', parameters=params, output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='levine_closed'),
        DeclareLaunchArgument('sx', default_value='0.0'),
        DeclareLaunchArgument('sy', default_value='0.0'),
        DeclareLaunchArgument('stheta', default_value='0.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gap_follow', default_value='true'),
        DeclareLaunchArgument('preset', default_value='',
                              description='config/<이름>.yaml 프리셋 (gap_safe | gap_fast | sim_baseline)'),
        DeclareLaunchArgument('debug', default_value='false', description='/gap/* 디버그 토픽'),
        DeclareLaunchArgument('rviz_config', default_value='', description='rviz 설정 파일 (기본 gym_bridge.rviz)'),
        DeclareLaunchArgument('overrides', default_value='',
                              description='gap_follow params.yaml 위에 덮어쓸 yaml (선택)'),
        OpaqueFunction(function=_setup),
    ])
