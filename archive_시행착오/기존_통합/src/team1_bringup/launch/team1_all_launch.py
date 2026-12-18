"""전체 통합 실행: 차량(조이스틱·VESC·mux·deadman_gate·LiDAR) + 카메라 드라이버 + 팀 노드(카메라·LiDAR·mode_manager).

⚠ 자율주행 노드가 함께 뜬다. 켜기 전에 다른 사람이 VESC·mux·카메라를 이미 켜 두지 않았는지 확인.
명령 경로는 하나: 카메라 /drive_vision · LiDAR /drive_lidar → mode_manager → /drive_auto
                  → deadman_gate (RB 누르는 동안만, 속도 상한 max_speed) → /drive → ackermann_mux → VESC

  ros2 launch team1_bringup team1_all_launch.py vesc_config:=$T/vesc_team1.yaml
  ros2 launch team1_bringup team1_all_launch.py max_speed:=0.6              # 기본 0.8 (params.yaml), 최대 1.0
  ros2 launch team1_bringup team1_all_launch.py use_camera:=false           # 카메라 드라이버가 이미 떠 있을 때
  ros2 launch team1_bringup team1_all_launch.py use_base:=false use_lidar:=false use_camera:=false   # 팀 노드 + deadman_gate 만
  ros2 launch team1_bringup team1_all_launch.py vision_pkg:=<패키지> vision_exec:=<실행파일> vision_name:=<노드 이름> \\
      image_topic:=<영상 토픽> vision_drive_out:=<주행 토픽>

카메라 노드 인자는 team1_launch.py, 차량 쪽 인자(use_base, use_lidar, vesc_config, lidar_params ...)는 car_bringup_launch.py 참고.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _camera(context):
    v = lambda n: LaunchConfiguration(n).perform(context)
    if v('use_camera').lower() not in ('true', '1'):
        return []
    try:
        share = get_package_share_directory(v('camera_pkg'))
    except PackageNotFoundError:
        raise RuntimeError(f"카메라 패키지 {v('camera_pkg')} 없음. 카메라 없이 켜려면 use_camera:=false") from None
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', v('camera_launch'))),
        launch_arguments={'camera_type': v('camera_type'), 'camera_name': v('camera_name'),
                          'serial': "'" + v('camera_serial') + "'"}.items())]


def generate_launch_description():
    here = os.path.join(get_package_share_directory('team1_bringup'), 'launch')

    def include(name, **kw):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(here, name)), launch_arguments=kw.items())

    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='true', description='카메라 드라이버'),
        DeclareLaunchArgument('camera_pkg', default_value='spinnaker_camera_driver'),
        DeclareLaunchArgument('camera_launch', default_value='driver_node.launch.py'),
        DeclareLaunchArgument('camera_name', default_value='flir_camera',
                              description='카메라 노드 이름. 바꾸면 image_topic 도 같이 바꿀 것'),
        DeclareLaunchArgument('camera_type', default_value='blackfly_s'),
        DeclareLaunchArgument('camera_serial', default_value='25320910', description='따옴표 없이 숫자만'),
        include('car_bringup_launch.py'),
        OpaqueFunction(function=_camera),
        include('team1_launch.py', drive_out='/drive_auto'),   # deadman_gate 우회 금지 → 고정
    ])
