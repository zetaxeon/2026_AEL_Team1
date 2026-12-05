"""Pure pursuit (ROS 의존성 없음).

좌표계: IRCV 3주차와 동일한 지면 좌표계 {G} — X 전방, Y 좌측 [m].
waypoint (x, y)를 향해 가는 조향각 δ = atan(2 L sin α / l_d).
"""

import math


def pure_pursuit_steer(wp_x, wp_y, wheelbase, max_steer_rad):
    ld = math.hypot(wp_x, wp_y)
    if ld < 1e-6:
        return 0.0
    alpha = math.atan2(wp_y, wp_x)
    delta = math.atan2(2.0 * wheelbase * math.sin(alpha), ld)
    return max(-max_steer_rad, min(max_steer_rad, delta))


def speed_from_steer(delta, v_max, v_min, max_steer_rad):
    """조향이 클수록 감속 (선형). 랩타임 튜닝 시작점."""
    ratio = min(1.0, abs(delta) / max_steer_rad) if max_steer_rad > 0 else 0.0
    return v_max - (v_max - v_min) * ratio
