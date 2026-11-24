"""팀1 자율주행 노드 일괄 실행.

f1tenth_stack(bringup_launch.py)과 카메라 드라이버는 별도 터미널에서 먼저 띄운다.
실차는 car_bringup_launch.py (f1tenth_stack + TEA + deadman_gate) 를 먼저 띄운다.
mode_manager 출력은 기본 /drive_auto → deadman_gate(RB 누르는 동안만) → /drive.
deadman 없이 바로 mux 로 보내려면 drive_out:=/drive (권장 안 함).

  ros2 launch team1_bringup team1_launch.py
  ros2 launch team1_bringup team1_launch.py lidar_exec:=''          # LiDAR 노드 끔
  ros2 launch team1_bringup team1_launch.py lidar_pkg:=wall_follow lidar_exec:=wall_follow_node.py

LiDAR 노드 기본값은 gap_follow/gap_follow_node. 출력 /drive 는 /drive_lidar 로 리매핑되고,
파라미터는 config/params.yaml 의 gap_follow 섹션.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('team1_bringup'),
                          'config', 'params.yaml')

    lidar_pkg = LaunchConfiguration('lidar_pkg')
    lidar_exec = LaunchConfiguration('lidar_exec')
    use_vision = LaunchConfiguration('use_vision')

    return LaunchDescription([
        DeclareLaunchArgument('lidar_pkg', default_value='gap_follow'),
        DeclareLaunchArgument('lidar_exec', default_value='gap_follow_node',
                              description="LiDAR 실행파일 이름. ''이면 LiDAR 노드 끔"),
        DeclareLaunchArgument('use_vision', default_value='true'),
        DeclareLaunchArgument('drive_out', default_value='/drive_auto',
                              description='mode_manager 출력. 기본 /drive_auto (deadman_gate 경유)'),

        Node(package='mode_manager', executable='mode_manager_node',
             name='mode_manager', parameters=[params], output='screen',
             remappings=[('/drive', LaunchConfiguration('drive_out'))]),

        Node(package='lane_follow', executable='lane_follow_node',
             name='lane_follow', parameters=[params], output='screen',
             condition=IfCondition(use_vision)),

        Node(package=lidar_pkg, executable=lidar_exec,
             parameters=[params], output='screen',
             remappings=[('/drive', '/drive_lidar')],
             condition=IfCondition(PythonExpression(["'", lidar_exec, "' != ''"]))),
    ])
