"""1205 통합주행: 카메라 차선 주행기 + 라이다 Gap Follow 주행기 + mode_manager 전환.

  /flir_camera/image_raw → camera/camera_lane_follower.py ─ /drive_vision ─┐
  /scan → gap_follow (원본 폴더에서 빌드) ──────────────── /drive_lidar ─┼→ switch/mode_manager_node.py → /drive_auto
  /scan ──────────────────────────────────────────────────────────────────┘        └→ /mode
  /drive_auto → trial_deadman_gate (RB, common/deadman.yaml) → /drive → ackermann_mux (LB 우선) → VESC

하드웨어(조이스틱·VESC·mux·라이다 드라이버)는 1205_1710_카메라통합용_original 의 것을 그대로 씀.
실행은 run_integrated.sh 로 (환경 변수·원본 install 을 맞춰 줌).

인자:
  mode:=auto     카메라로 출발, 덕트에서 라이다로 전환 (기본)
  mode:=vision   카메라만 (전환 안 함)
  mode:=lidar    라이다만 (전환 안 함)
  camera_driver:=false   카메라 드라이버를 따로 띄울 때
  record:=false          bag 기록 끔
"""
from pathlib import Path
import importlib.util

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
ORIG = HERE.parent / '1205_1710_카메라통합용_original'
ORIG_CFG = ORIG / 'team1_bringup' / 'config'
NEVER = 1000000000   # 전환 잠금용 스캔 수


def _modules(context):
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in ('auto', 'vision', 'lidar'):
        raise RuntimeError(f"mode 는 auto | vision | lidar (받은 값: {mode})")
    lock = {}
    if mode == 'vision':
        lock = {'initial_mode': 'VISION', 'enter_count': NEVER}
    elif mode == 'lidar':
        lock = {'initial_mode': 'LIDAR', 'allow_return': False}

    cam = HERE / 'camera'
    acts = [
        # 라이다 드라이버 (원본 설정 그대로)
        Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
             name='ydlidar_ros2_driver_node', namespace='corner_trial',
             parameters=[str(ORIG_CFG / 'corner_lidar.yaml')], remappings=[('scan', '/scan')], output='screen'),
        # 라이다 주행기 → /drive_lidar
        Node(package='gap_follow', executable='gap_follow_node', name='gap_follow', namespace='corner_trial',
             parameters=[str(HERE / 'lidar' / 'lidar_drive.yaml')], output='screen'),
        # 카메라 주행기 → /drive_vision
        ExecuteProcess(cmd=['python3', str(cam / 'camera_lane_follower.py'), '--ros-args',
                            '--params-file', str(cam / 'camera_drive.yaml'),
                            '-p', f"ost_path:={cam / 'ost.yaml'}",
                            '-p', f"ground_transform_path:={cam / 'H_i2g_candidate_640.npy'}"],
                       output='screen'),
        # 전환 → /drive_auto
        ExecuteProcess(cmd=['python3', str(HERE / 'switch' / 'mode_manager_node.py'), '--ros-args',
                            '--params-file', str(HERE / 'switch' / 'mode_switch.yaml'),
                            '-r', '/drive:=/drive_auto']
                       + sum((['-p', f'{k}:={v}'] for k, v in lock.items()), []),
                       output='screen'),
        # 데드맨 RB → /drive
        ExecuteProcess(cmd=['python3', str(ORIG / 'trial_deadman_gate.py'), '--ros-args',
                            '--params-file', str(HERE / 'common' / 'deadman.yaml')],
                       output='screen'),
    ]
    return acts


def generate_launch_description():
    # 조이스틱 · 수동 가드(LB) · ackermann_mux · VESC : 원본 manual_launch.py (AEL_DRIVE_MODE=lidar_auto 일 때 자율 mux)
    spec = importlib.util.spec_from_file_location('orig_manual_launch', ORIG / 'manual_launch.py')
    base = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(base)
    ld = base.generate_launch_description()

    lc = LaunchConfiguration
    for a in [DeclareLaunchArgument('mode', default_value='auto', description='auto | vision | lidar'),
              DeclareLaunchArgument('camera_driver', default_value='true'),
              DeclareLaunchArgument('camera_params', default_value=str(HERE / 'camera' / 'camera_driver.yaml')),
              DeclareLaunchArgument('record', default_value='true')]:
        ld.add_action(a)

    ld.add_action(Node(package='spinnaker_camera_driver', executable='camera_driver_node', name='flir_camera',
                       parameters=[lc('camera_params')], output='screen',
                       condition=IfCondition(lc('camera_driver'))))
    ld.add_action(OpaqueFunction(function=_modules))
    ld.add_action(ExecuteProcess(cmd=['python3', str(HERE / 'common' / 'record_drive.py')],
                                 respawn=True, respawn_delay=3.0, output='screen',
                                 condition=IfCondition(lc('record'))))
    return ld
