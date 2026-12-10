"""Read/write camera_drive.yaml speed params and apply live via ros2 param set."""
from __future__ import annotations
import os, re, subprocess
from pathlib import Path

CAMERA_YAML = Path('/home/hyu/team1_integration_1205/1205_통합주행/camera/camera_drive.yaml')
LIMITS = {
    'speed': (0.5, 3.5),
    'min_speed': (0.5, 3.0),
    'accel': (0.1, 5.0),
    'decel': (1.0, 6.0),
}

def read_camera_speed() -> dict:
    vals = {'speed': 2.0, 'min_speed': 1.2, 'accel': 2.5, 'decel': 3.0}
    if not CAMERA_YAML.exists():
        return {'ok': False, 'error': 'camera_drive.yaml 없음', 'values': vals}
    text = CAMERA_YAML.read_text(encoding='utf-8')
    for k in vals:
        m = re.search(rf'^\s+{k}:\s*([0-9.]+)', text, flags=re.MULTILINE)
        if m:
            vals[k] = round(float(m.group(1)), 2)
    return {'ok': True, 'values': vals, 'yaml_path': str(CAMERA_YAML)}

def write_camera_speed(payload: dict) -> dict:
    cur = read_camera_speed()['values']
    new_vals = dict(cur)
    for k, (lo, hi) in LIMITS.items():
        if k in payload and payload[k] is not None:
            v = float(payload[k])
            new_vals[k] = round(max(lo, min(hi, v)), 2)
    if new_vals['min_speed'] > new_vals['speed']:
        new_vals['min_speed'] = new_vals['speed']

    if CAMERA_YAML.exists():
        text = CAMERA_YAML.read_text(encoding='utf-8')
        for k, v in new_vals.items():
            text = re.sub(
                rf'^(\s+{k}:\s*)([0-9.]+)',
                lambda m, val=v: f'{m.group(1)}{val:.2f}',
                text,
                count=1,
                flags=re.MULTILINE,
            )
        CAMERA_YAML.write_text(text, encoding='utf-8')

    # Apply live to running /camera_lane_follower (non-fatal if node not running)
    live_ok = False
    live_msg = ''
    tmp = Path('/tmp/cam_speed_live.yaml')
    tmp.write_text(
        '/camera_lane_follower:\n  ros__parameters:\n'
        + ''.join(f'    {k}: {new_vals[k]:.2f}\n' for k in ('speed', 'min_speed', 'accel', 'decel')),
        encoding='utf-8',
    )
    cmd = (
        'source /opt/ros/humble/setup.bash && '
        'export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 && '
        f'ros2 param load /camera_lane_follower "{tmp}"'
    )
    try:
        res = subprocess.run(['bash', '-lc', cmd], capture_output=True, text=True, timeout=8.0)
        live_ok = (res.returncode == 0)
        live_msg = '실행 중인 카메라 노드에 즉시 반영됨' if live_ok else (res.stderr.strip() or 'YAML 저장 완료 (노드 미실행)')
    except Exception as exc:
        live_msg = f'YAML 저장 완료 (실시간 반영 실패: {exc})'

    return {'ok': True, 'values': new_vals, 'live_applied': live_ok, 'message': live_msg}


_GAP_DRIVER_STATE = {"mode": "hysteresis", "gap_hyst_bonus": 0.22}

def read_gap_driver():
    import subprocess
    try:
        cmd = "source /opt/ros/humble/setup.bash && source ~/f1tenth_ws/install/setup.bash && export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 && ros2 param get /corner_trial/gap_follow gap_hyst_bonus"
        p = subprocess.run(["bash", "-lc", cmd], capture_output=True, text=True, timeout=3.0)
        if p.returncode == 0 and "Double value is:" in p.stdout:
            val = float(p.stdout.split("Double value is:")[1].strip())
            mode = "hysteresis" if val > 0.001 else "original"
            _GAP_DRIVER_STATE.update(mode=mode, gap_hyst_bonus=val)
    except Exception:
        pass
    return {"ok": True, **_GAP_DRIVER_STATE}

def write_gap_driver(payload):
    import subprocess
    mode = str((payload or {}).get("mode", "hysteresis")).strip().lower()
    if mode not in ("original", "hysteresis"):
        raise ValueError("mode must be original or hysteresis")
    val = 0.0 if mode == "original" else 0.22
    _GAP_DRIVER_STATE.update(mode=mode, gap_hyst_bonus=val)
    live_ok = False
    err = ""
    try:
        cmd = f"source /opt/ros/humble/setup.bash && source ~/f1tenth_ws/install/setup.bash && export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 && ros2 param set /corner_trial/gap_follow gap_hyst_bonus {val}"
        p = subprocess.run(["bash", "-lc", cmd], capture_output=True, text=True, timeout=4.0)
        live_ok = (p.returncode == 0)
        if not live_ok:
            err = (p.stderr or p.stdout or "").strip()[:160]
    except Exception as e:
        err = str(e)
    return {"ok": True, "mode": mode, "gap_hyst_bonus": val, "live_applied": live_ok, "error": err}
