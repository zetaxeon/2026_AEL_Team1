"""Scan-only outside preparation and committed corner entry.

The controller uses the same preprocessed scan as FTG, never a simulator map or
ground-truth pose. Both the ROS node and evaluator call this stateful wrapper.
Point-cloud rollouts reject observed obstacles; they do not certify hidden space.
"""

import numpy as np

from gap_follow.core import compute_drive, limit_steer_rate, pure_pursuit_steer


def scan_points(dbg, angle_min, angle_increment, cfg):
    r = np.asarray(dbg.get('pre', []), float)
    s0 = dbg.get('roi', (0, 0))[0]
    angles = angle_min + (s0 + np.arange(r.size)) * angle_increment
    valid = np.isfinite(r) & (r > 0)
    p = np.column_stack((r[valid] * np.cos(angles[valid]) + cfg.lidar_offset_x,
                         r[valid] * np.sin(angles[valid])))
    return r, angles, p


def corner_direction(r, angles, front, cfg):
    """Require a transverse front wall and an asymmetric visible side opening."""
    if not 0 < front < cfg.corner_detect_distance:
        return 0
    # A narrow fit sees the transverse wall before an inside wall contaminates it.
    mask = np.isfinite(r) & (np.abs(angles) <= np.deg2rad(min(8.0, cfg.front_block_fit_deg)))
    if mask.sum() < 10:
        return 0
    x, y = r[mask] * np.cos(angles[mask]), r[mask] * np.sin(angles[mask])
    if np.ptp(y) < 0.15:
        return 0
    slope, intercept = np.polyfit(y, x, 1)
    if (abs(np.arctan(slope)) > np.deg2rad(cfg.front_block_max_incidence_deg)
            or np.quantile(np.abs(x - (slope * y + intercept)), 0.8) > 0.08):
        return 0
    sectors = []
    for direction in (1, -1):
        sector = np.isfinite(r) & (direction * angles >= np.deg2rad(10)) & \
                 (direction * angles <= np.deg2rad(45))
        if sector.sum() < 10:
            return 0
        sectors.append(r[sector])
    # Preserve broad-gap detection and also see an exit occupying only a small
    # part of this sector. A single upper quantile can hide the broad-gap cue.
    # Cover intermediate opening widths so scan confirmation does not drop out.
    quantiles = np.linspace(0.7, cfg.corner_open_quantile, 5)
    differences = np.quantile(sectors[0], quantiles) - np.quantile(sectors[1], quantiles)
    difference = float(differences[np.argmax(np.abs(differences))])
    if abs(difference) < cfg.corner_open_difference:
        return 0
    direction = 1 if difference > 0 else -1
    if np.any(direction * differences < -cfg.corner_open_difference):
        return 0  # conflicting openings are not a committed corner direction
    # A box face lies on the blocked side. A corner's transverse wall continues
    # beyond the vehicle into the visible exit side; require that support.
    valid = np.isfinite(r)
    px, py = r[valid] * np.cos(angles[valid]), r[valid] * np.sin(angles[valid])
    on_wall = np.abs(px - slope * py - intercept) < 0.06
    q = direction * py
    support = on_wall & (q > 0.45)
    # Require continuous transverse-wall support from the forward ray into the
    # exit. Unrelated walls beyond a box must not count as one corner wall.
    continuous = all(np.count_nonzero(on_wall & (q >= lo) & (q < lo + 0.12)) >= 2
                     for lo in (0.0, 0.12, 0.24, 0.36))
    if support.sum() < 6 or not continuous:
        return 0
    return direction


def outside_target(points, direction, cfg, wall_margin=None):
    """Follow the outside wall with a bounded lateral target and body clearance."""
    x, y = points[:, 0], direction * points[:, 1]
    mask = (x >= -0.05) & (x <= 1.1) & (y < -cfg.car_width / 2)
    if mask.sum() < 10 or np.ptp(x[mask]) < 0.25:
        return None
    slope, intercept = np.polyfit(x[mask], y[mask], 1)
    residual = np.abs(y[mask] - slope * x[mask] - intercept)
    keep = residual <= max(0.04, float(np.quantile(residual, 0.6)))
    if keep.sum() < 8:
        return None
    slope, intercept = np.polyfit(x[mask][keep], y[mask][keep], 1)
    if abs(slope) > np.tan(np.deg2rad(25)):
        return None
    look = cfg.corner_lookahead
    margin = cfg.corner_wall_margin if wall_margin is None else wall_margin
    lateral = slope * look + intercept + cfg.car_width / 2 + margin
    lateral = float(np.clip(lateral, -cfg.corner_outside_offset, 0.10))
    return look, direction * lateral


def rollout_poses(steer, distance, cfg):
    """Rear-axle poses along a constant-curvature path, including the start."""
    s = np.linspace(0.0, distance, max(3, int(np.ceil(distance / 0.04)) + 1))
    curvature = np.tan(steer) / cfg.wheelbase
    yaw = curvature * s
    if abs(curvature) < 1e-8:
        x, y = s, np.zeros_like(s)
    else:
        x, y = np.sin(yaw) / curvature, (1 - np.cos(yaw)) / curvature
    return x, y, yaw


def poses_clearance(points, poses, cfg):
    """Observed point-to-rectangle clearance; vehicle dimensions are unchanged."""
    if len(points) == 0:
        return 0.0
    x, y, yaw = poses
    dx, dy = points[None, :, 0] - x[:, None], points[None, :, 1] - y[:, None]
    c, sn = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
    longitudinal, lateral = c * dx + sn * dy, -sn * dx + c * dy
    ox = np.maximum(np.maximum(longitudinal - cfg.car_front,
                               -cfg.car_rear - longitudinal), 0)
    oy = np.maximum(np.abs(lateral) - cfg.car_width / 2, 0)
    return float(np.hypot(ox, oy).min())


def rollout_clearance(points, steer, distance, cfg):
    """Minimum observed point-to-rectangle clearance along a bicycle rollout."""
    return poses_clearance(points, rollout_poses(steer, distance, cfg), cfg)


def entry_clearance(points, prev_steer, speed, turn_steer, cfg):
    """Check turn entry after the remaining motion during actuator latency.

    Both ends of the configured delay interval must preserve the same body
    clearance. This is an onset preview, not permission to reduce the margin.
    """
    radius = cfg.wheelbase / abs(np.tan(turn_steer))
    velocity = max(0.0, speed) * cfg.corner_speed_uncertainty
    clearances = []
    for delay in (cfg.corner_turn_delay_min, cfg.corner_turn_delay_max):
        px, py, pa = rollout_poses(prev_steer, velocity * delay, cfg)
        tx, ty, ta = rollout_poses(turn_steer, radius * (np.pi / 2 + abs(pa[-1])), cfg)
        c, s = np.cos(pa[-1]), np.sin(pa[-1])
        poses = (np.r_[px, px[-1] + c * tx - s * ty],
                 np.r_[py, py[-1] + s * tx + c * ty], np.r_[pa, pa[-1] + ta])
        clearances.append(poses_clearance(points, poses, cfg))
    return min(clearances)


class DriveController:
    def __init__(self):
        self.reset()

    def reset(self):
        self.phase = 'FOLLOW'
        self.direction = 0
        self.candidate = 0
        self.confirm = 0
        self.exit_count = 0
        self.age = 0.0
        self.turn_yaw = 0.0
        self.cooldown = 0.0
        self.prev_steer = 0.0
        self.prev_speed = 0.0
        self.outside_margin = None
        self.opposite_count = 0

    def compute(self, ranges, angle_min, angle_increment, cfg, dt=0.05,
                range_min=0.0, range_max=np.inf):
        steer, speed, dbg = compute_drive(ranges, angle_min, angle_increment, cfg,
                                          range_min=range_min, range_max=range_max)
        dt = float(np.clip(dt, 0.0, 0.2))
        self.cooldown = max(0.0, self.cooldown - dt)
        active = cfg.algorithm == 'improved' and cfg.use_corner_entry
        if not active:
            self.phase, self.direction, self.confirm = 'FOLLOW', 0, 0
        elif 'pre' not in dbg or not np.isfinite(dbg['pre']).any():
            # Dropout is never a reason to continue a remembered turning command.
            steer, speed = 0.0, 0.0
        else:
            r, angles, points = scan_points(dbg, angle_min, angle_increment, cfg)
            if self.phase == 'FOLLOW' and self.cooldown == 0:
                direction = corner_direction(r, angles, dbg.get('front', 0.0), cfg)
                self.confirm = self.confirm + 1 if direction and direction == self.candidate else 1
                self.candidate = direction
                if direction and self.confirm >= cfg.corner_confirm_scans:
                    self.phase, self.direction, self.age = 'PREPARE', direction, 0.0
                    self.outside_margin = None
                    self.opposite_count = 0
            if self.phase != 'FOLLOW':
                self.age += dt
                cap = np.deg2rad(cfg.max_steering_angle_deg)
                turn_steer = self.direction * cap
                speed = min(speed, cfg.corner_entry_speed)
                if self.phase == 'PREPARE':
                    direction = corner_direction(r, angles, dbg.get('front', 0.0), cfg)
                    opposite = (direction == -self.direction
                                or self.direction * dbg.get('alpha', 0) < -np.deg2rad(30))
                    self.opposite_count = self.opposite_count + 1 if opposite else 0
                    if (self.opposite_count >= cfg.corner_confirm_scans
                            or self.age > 5.0 or dbg.get('front', 0) > cfg.corner_detect_distance + 0.4):
                        self.phase, self.cooldown = 'FOLLOW', 0.4
                        self.confirm = 0
                    if self.outside_margin is None:
                        initial = outside_target(points, self.direction, cfg, 0.0)
                        if initial is not None:
                            # Initial target is clipped; obtain actual perpendicular wall distance.
                            q = self.direction * points[:, 1]
                            near = (points[:, 0] > 0) & (points[:, 0] < 0.6) & (q < -cfg.car_width / 2)
                            if near.sum() >= 5:
                                self.outside_margin = max(cfg.corner_wall_margin,
                                    float(np.median(-q[near])) - cfg.car_width / 2 - cfg.corner_outside_offset)
                    target = outside_target(points, self.direction, cfg, self.outside_margin)
                    if target is not None and self.phase == 'PREPARE':
                        tx, ty = target
                        steer = float(np.arctan2(2 * cfg.wheelbase * ty, tx * tx + ty * ty))
                        dbg.update(alpha=float(np.arctan2(ty, tx - cfg.lidar_offset_x)),
                                   target_dist=float(np.hypot(tx - cfg.lidar_offset_x, ty)))
                    arc_clear = entry_clearance(points, self.prev_steer, self.prev_speed,
                                                turn_steer, cfg)
                    dbg['corner_arc_clearance'] = arc_clear
                    if (self.phase == 'PREPARE' and 0 < dbg.get('front', 0) <= cfg.corner_turn_distance
                            and arc_clear >= cfg.corner_path_margin):
                        self.phase, self.age, self.turn_yaw = 'TURN', 0.0, 0.0
                        self.exit_count = 0
                        steer = turn_steer
                if self.phase == 'TURN':
                    self.turn_yaw += abs(self.prev_speed * np.tan(self.prev_steer) / cfg.wheelbase) * dt
                    exit_visible = (self.age >= 0.5
                                    and abs(dbg.get('alpha', np.pi)) < np.deg2rad(15)
                                    and dbg.get('front', 0) > cfg.corner_detect_distance)
                    if self.turn_yaw < np.deg2rad(55) and not exit_visible:
                        steer = turn_steer
                    else:
                        steer = pure_pursuit_steer(dbg.get('alpha', 0),
                                                   dbg.get('target_dist', cfg.max_range),
                                                   cfg.wheelbase, cfg.pp_lookahead_min,
                                                   cfg.corner_lookahead, cfg.lidar_offset_x)
                    # Command integration is approximate: real velocity can lag
                    # a reduced setpoint. Observed exit alignment takes priority.
                    self.exit_count = self.exit_count + 1 if exit_visible else 0
                    if self.exit_count >= cfg.corner_exit_scans:
                        self.phase, self.cooldown = 'FOLLOW', cfg.corner_cooldown
                steer = float(np.clip(steer, -cap, cap))
                clearance = rollout_clearance(points, steer, cfg.corner_check_distance, cfg)
                dbg['corner_path_clearance'] = clearance
                if clearance < cfg.corner_path_margin or self.age > cfg.corner_max_time:
                    speed = 0.0
                    dbg['corner_blocked'] = True
        if cfg.steer_rate_limit_active:
            steer = limit_steer_rate(self.prev_steer, steer, np.deg2rad(cfg.max_steer_rate_deg), dt)
        steer = float(np.clip(steer, -np.deg2rad(cfg.max_steering_angle_deg),
                              np.deg2rad(cfg.max_steering_angle_deg)))
        if active and self.phase != 'FOLLOW' and 'pre' in dbg and np.isfinite(dbg['pre']).any():
            # Check the command that will actually be published after the slew limit.
            _, _, points = scan_points(dbg, angle_min, angle_increment, cfg)
            if rollout_clearance(points, steer, cfg.corner_check_distance, cfg) < cfg.corner_path_margin:
                speed = 0.0
                dbg['corner_blocked'] = True
        dbg.update(corner_phase=self.phase, corner_direction=self.direction,
                   corner_turn_yaw=float(self.turn_yaw))
        self.prev_steer, self.prev_speed = steer, speed
        return steer, speed, dbg
