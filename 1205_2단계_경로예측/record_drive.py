#!/usr/bin/env python3
"""New output path on every recorder start; independent from vehicle control."""
from pathlib import Path
from datetime import datetime
import os
root = Path(__file__).resolve().parent / 'bags'
root.mkdir(exist_ok=True)
output = root / datetime.now().strftime('drive_%Y%m%d_%H%M%S_%f')
os.execvp('ros2', ['ros2', 'bag', 'record', '-s', 'sqlite3', '-o', str(output),
    '--max-bag-duration', '300', '/scan', '/joy', '/drive_auto', '/drive', '/teleop',
    '/manual_trial/ackermann', '/commands/motor/speed', '/commands/servo/position',
    '/corner_trial/multistage_trial/multistage_status', '/sensors/core', '/sensors/servo_position_command', '/odom', '/rosout', '/parameter_events'])
