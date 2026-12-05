"""시뮬 + gap_follow(debug:=true) + RViz(gap_debug.rviz) 한 번에.

  ros2 launch team1_bringup sim_gap_debug_launch.py                      # track_w1.0_b0.4, gap_safe
  ros2 launch team1_bringup sim_gap_debug_launch.py preset:=gap_fast map:=track_w1.0_b0.5
  ros2 param set /gap_follow target_mode balanced                        # 실행 중 변경

출발 자세 기본값 = LiDAR 구간 시작(카메라 구간 끝, 맵 meta 의 lidar_start). rviz 는 일반 터미널에서.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('team1_bringup')
    args = [('map', 'track_w1.0_b0.4'), ('sx', '4.9775'), ('sy', '0.2989'), ('stheta', '1.7208'),
            ('preset', 'gap_safe'), ('overrides', '')]
    decl = [DeclareLaunchArgument(k, default_value=v) for k, v in args]
    inc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim_track_launch.py')),
        launch_arguments={**{k: LaunchConfiguration(k) for k, _ in args},
                          'debug': 'true', 'rviz': 'true', 'gap_follow': 'true',
                          'rviz_config': os.path.join(share, 'rviz', 'gap_debug.rviz')}.items())
    return LaunchDescription(decl + [inc])
