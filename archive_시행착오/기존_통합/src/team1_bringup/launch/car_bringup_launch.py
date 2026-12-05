"""실차 bringup: f1tenth_stack(조이스틱·VESC·ackermann_mux, LiDAR 제외) + YDLIDAR TEA 드라이버 + LiDAR TF.

원본 파일을 못 찾아 11/22 새로 작성. 기준:
  - f1tenth_system humble-devel  f1tenth_stack/launch/no_lidar_bringup_launch.py (Hokuyo urg_node 대신 TEA)
  - ydlidar_ros2_driver humble   launch/ydlidar_launch.py, params/TEA.yaml
실차(Jetson)에서만 실행. 데스크탑에는 f1tenth_stack·ydlidar_ros2_driver 가 없어서 실행 안 됨.

데드맨(기본 포함): deadman_gate 가 RB(params.yaml deadman_gate.button) 를 누르는 동안만 /drive_auto → /drive.
  떼거나 /joy·명령이 끊기면 속도 0. 자율주행 노드(gap_follow·mode_manager)는 /drive_auto 로 발행해야 함.
  사람 조종 LB(/teleop, 우선순위 100)는 항상 우선.

  ros2 launch team1_bringup car_bringup_launch.py                      # 전부
  ros2 launch team1_bringup car_bringup_launch.py use_lidar:=false     # 1단계: 바퀴 띄우고 구동만
  ros2 launch team1_bringup car_bringup_launch.py use_base:=false      # 2단계: LiDAR 만
  ros2 launch team1_bringup car_bringup_launch.py vesc_config:=<yaml>  # VESC 설정 바꿔 끼우기 (조향 영점 등)

토픽: /scan (TEA) · /drive_auto → deadman_gate(RB) → /drive → ackermann_mux(navigation, 우선순위 10)
      · /teleop(조이스틱 LB, 우선순위 100) → /ackermann_drive → VESC
팀 노드(mode_manager·lane_follow·gap_follow)는 별도: team1_launch.py 또는 docs/car_day_checklist.md 6단계.

TODO 현장 (docs/car_day_checklist.md):
  - VESC 포트: f1tenth_stack config/vesc.yaml 의 port (기본 /dev/sensors/vesc — udev 규칙 없으면 /dev/ttyACM0 등)
  - VESC 조향 영점·게인: vesc.yaml steering_angle_to_servo_offset / _gain, speed_to_erpm_gain (1회차 캘리브레이션 값 확인)
  - LiDAR IP/포트·frame_id·방향: config/lidar_tea.yaml
  - LiDAR TF: laser_x 0.29 m (뒷축→LiDAR 실측 11/19), laser_z = LiDAR 높이 0.13 m(바닥 기준) − base_link 높이(미측정)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _deadman(context):
    """max_speed 인자를 줬을 때만 params.yaml 값을 덮어씀."""
    lc = LaunchConfiguration
    params = [lc('team_params')]
    if lc('max_speed').perform(context) != '':
        params.append({'max_speed': ParameterValue(lc('max_speed'), value_type=float)})
    return [Node(package='team1_bringup', executable='deadman_gate', name='deadman_gate', output='screen',
                 parameters=params, condition=IfCondition(lc('use_deadman')))]


def generate_launch_description():
    team = get_package_share_directory('team1_bringup')
    lc = LaunchConfiguration

    args = [
        DeclareLaunchArgument('use_base', default_value='true',
                              description='f1tenth_stack (조이스틱·VESC·mux)'),
        DeclareLaunchArgument('use_lidar', default_value='true', description='YDLIDAR TEA 드라이버 + TF'),
        DeclareLaunchArgument('use_deadman', default_value='true',
                              description='deadman_gate (RB 누르는 동안만 /drive_auto → /drive). 끄지 말 것'),
        DeclareLaunchArgument('team_params', default_value=os.path.join(team, 'config', 'params.yaml'),
                              description='deadman_gate 파라미터(button 등)가 있는 파일'),
        DeclareLaunchArgument('max_speed', default_value='',
                              description='[m/s] 자율주행 최종 상한. 비우면 params.yaml (0.8). 최대 1.0'),
        DeclareLaunchArgument('joy_config', default_value=os.path.join(team, 'config', 'joy_teleop_slow.yaml'),
                              description='f1tenth_stack 기본값은 조향 축 2·5 m/s 라 쓰지 않음'),
        DeclareLaunchArgument('lidar_params', default_value=os.path.join(team, 'config', 'lidar_tea.yaml')),
        DeclareLaunchArgument('laser_frame', default_value='laser_frame',
                              description='lidar_tea.yaml frame_id 와 같게. TODO 현장 확인'),
        DeclareLaunchArgument('laser_x', default_value='0.29', description='[m] base_link(뒷축)→LiDAR 앞 (실측 11/19)'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.13',
                              description='[m] TODO: 지금은 바닥 기준 높이. base_link 높이 재면 빼기 (2D 주행엔 영향 없음)'),
        DeclareLaunchArgument('laser_yaw', default_value='0.0',
                              description='[rad] TODO: RViz 에서 정면이 뒤로 보이면 3.14159'),
    ]
    acts = []

    # f1tenth_stack: joy, joy_teleop, ackermann_to_vesc, vesc_to_odom, vesc_driver, ackermann_mux (+ 안 쓰는 base_link→laser TF)
    # vesc_config 등 인자는 그대로 넘어감 (ros2 launch ... vesc_config:=<yaml>)
    try:
        f1 = get_package_share_directory('f1tenth_stack')
        acts.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(f1, 'launch', 'no_lidar_bringup_launch.py')),
            condition=IfCondition(lc('use_base'))))
    except Exception:  # noqa: BLE001  데스크탑 등 f1tenth_stack 없는 곳
        print('[car_bringup] f1tenth_stack 없음 → use_base 무시')

    acts.append(OpaqueFunction(function=_deadman))
    acts.append(Node(
        package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node', output='screen', emulate_tty=True,
        parameters=[lc('lidar_params')], condition=IfCondition(lc('use_lidar'))))
    acts.append(Node(
        package='tf2_ros', executable='static_transform_publisher', name='static_tf_base_to_tea',
        arguments=['--x', lc('laser_x'), '--y', lc('laser_y'), '--z', lc('laser_z'),
                   '--yaw', lc('laser_yaw'), '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', lc('laser_frame')],
        condition=IfCondition(lc('use_lidar'))))

    return LaunchDescription(args + acts)
