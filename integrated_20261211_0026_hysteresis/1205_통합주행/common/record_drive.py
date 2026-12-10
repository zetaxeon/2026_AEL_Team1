#!/usr/bin/env python3
"""통합주행 bag 기록 (원본 record_drive.py + 카메라·전환 토픽). 시작할 때마다 새 폴더, 300초마다 나눔."""
from pathlib import Path
from datetime import datetime
import os
root = Path(__file__).resolve().parent.parent / 'bags'
root.mkdir(exist_ok=True)
output = root / datetime.now().strftime('drive_%Y%m%d_%H%M%S_%f')
os.execvp('ros2', ['ros2', 'bag', 'record', '-s', 'sqlite3', '-o', str(output), '--max-bag-duration', '300',
    '/scan', '/joy', '/mode', '/drive_vision', '/drive_lidar', '/drive_auto', '/drive', '/teleop',
    '/camera_lane/target', '/manual_trial/ackermann', '/commands/motor/speed', '/commands/servo/position',
    '/sensors/core', '/sensors/servo_position_command', '/odom', '/rosout', '/parameter_events'])
