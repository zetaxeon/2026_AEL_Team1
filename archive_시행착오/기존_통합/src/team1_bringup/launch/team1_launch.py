"""팀1 자율주행 노드 일괄 실행.

f1tenth_stack(bringup_launch.py)과 카메라 드라이버는 별도 터미널에서 먼저 띄운다.
실차는 car_bringup_launch.py (f1tenth_stack + TEA + deadman_gate) 를 먼저 띄운다.
mode_manager 출력은 기본 /drive_auto → deadman_gate(RB 누르는 동안만) → /drive.
deadman 없이 바로 mux 로 보내려면 drive_out:=/drive (권장 안 함).

  ros2 launch team1_bringup team1_launch.py
  ros2 launch team1_bringup team1_launch.py use_gap:=false          # LiDAR 주행 노드 끔
  ros2 launch team1_bringup team1_launch.py lidar_pkg:=wall_follow lidar_exec:=wall_follow_node.py

카메라(구간1) 노드는 인자로 바꿔 끼움. 출력은 무엇이든 /drive_vision 으로 모은다 (deadman_gate 우회 방지):
  vision_pkg / vision_exec / vision_name   기본 lane_follow / lane_follow_node / lane_follow
  vision_params       추가 yaml ('' 이면 params.yaml 만). yaml 의 노드 이름은 vision_name 과 같아야 함
  image_topic         카메라 영상 토픽 (노드의 image_topic 파라미터로 넘김)
  vision_image_in     노드가 구독하는 토픽 이름이 코드에 박혀 있으면 그 이름 → image_topic 으로 리매핑
  vision_drive_out    노드가 발행하는 주행 토픽 이름 → /drive_vision 으로 리매핑

LiDAR 노드 기본값은 gap_follow/gap_follow_node. 출력 /drive 는 /drive_lidar 로 리매핑되고,
파라미터는 config/params.yaml 의 gap_follow 섹션.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _vision(context):
    v = lambda n: LaunchConfiguration(n).perform(context)
    params = [os.path.join(get_package_share_directory('team1_bringup'), 'config', 'params.yaml')]
    if v('vision_params'):
        params.append(v('vision_params'))
    params.append({'image_topic': v('image_topic')})
    outs = {'/drive_vision', v('vision_drive_out'), '/drive', '/drive_auto', '/ackermann_cmd', '/ackermann_drive'}
    remaps = [(t, '/drive_vision') for t in sorted(outs) if t != '/drive_vision']
    if v('vision_image_in'):
        remaps.append((v('vision_image_in'), v('image_topic')))
    return [Node(package=v('vision_pkg'), executable=v('vision_exec'), name=v('vision_name'),
                 parameters=params, output='screen', remappings=remaps,
                 condition=IfCondition(LaunchConfiguration('use_vision')))]


def generate_launch_description():
    params = os.path.join(get_package_share_directory('team1_bringup'),
                          'config', 'params.yaml')

    lidar_pkg = LaunchConfiguration('lidar_pkg')
    lidar_exec = LaunchConfiguration('lidar_exec')

    return LaunchDescription([
        DeclareLaunchArgument('lidar_pkg', default_value='gap_follow'),
        DeclareLaunchArgument('lidar_exec', default_value='gap_follow_node',
                              description='LiDAR 주행 노드 실행파일 이름'),
        DeclareLaunchArgument('use_gap', default_value='true', description='false 면 LiDAR 주행 노드 끔'),
        DeclareLaunchArgument('use_vision', default_value='true'),
        DeclareLaunchArgument('vision_pkg', default_value='lane_follow'),
        DeclareLaunchArgument('vision_exec', default_value='lane_follow_node'),
        DeclareLaunchArgument('vision_name', default_value='lane_follow'),
        DeclareLaunchArgument('vision_params', default_value='', description='카메라 노드 추가 yaml'),
        DeclareLaunchArgument('image_topic', default_value='/flir_camera/image_raw'),
        DeclareLaunchArgument('vision_image_in', default_value='',
                              description='카메라 노드가 구독하는 토픽 이름 (image_topic 파라미터가 없는 노드용)'),
        DeclareLaunchArgument('vision_drive_out', default_value='/drive_vision',
                              description='카메라 노드가 발행하는 주행 토픽 이름'),
        DeclareLaunchArgument('drive_out', default_value='/drive_auto',
                              description='mode_manager 출력. 기본 /drive_auto (deadman_gate 경유)'),

        Node(package='mode_manager', executable='mode_manager_node',
             name='mode_manager', parameters=[params], output='screen',
             remappings=[('/drive', LaunchConfiguration('drive_out'))]),

        OpaqueFunction(function=_vision),

        Node(package=lidar_pkg, executable=lidar_exec,
             parameters=[params], output='screen',
             remappings=[('/drive', '/drive_lidar')],
             condition=IfCondition(LaunchConfiguration('use_gap'))),
    ])
