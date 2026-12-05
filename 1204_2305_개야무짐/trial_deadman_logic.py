"""데드맨 판단 (ROS 없음 → pytest). deadman_gate 노드가 사용.

버튼을 누르고 있고(joy 메시지가 joy_timeout 안에 계속 오고), 자율주행 명령이 cmd_timeout 안이면 → 그 명령을 통과.
그 밖(버튼 뗌 / joy 끊김 / 명령 끊김 / 버튼 번호가 joy 범위 밖)은 → 정지(속도 0, 조향 0).

속도 상한: limit_drive 가 통과시키는 속도를 ±max_speed 로 자른다. max_speed 자체는 HARD_MAX_SPEED 를 못 넘는다.
"""

import math

HARD_MAX_SPEED = 5.0    # Trial workspace: user-authorized adjustable ceiling.


def valid_max_speed(value):
    """max_speed 파라미터로 쓸 수 있는 값인지 (유한, 0 ~ HARD_MAX_SPEED)."""
    return math.isfinite(value) and 0.0 <= value <= HARD_MAX_SPEED


def sanitize_max_speed(value):
    """시작할 때 쓰는 상한. 너무 크면 HARD_MAX_SPEED, NaN·inf·음수면 0(정지)."""
    if not math.isfinite(value) or value < 0.0:
        return 0.0
    return min(value, HARD_MAX_SPEED)


def limit_drive(speed, steer, max_speed):
    """(속도, 조향). 속도는 ±max_speed 로 자름(후진 포함). 속도·조향이 NaN·inf 면 정지 (0, 0)."""
    if not (math.isfinite(speed) and math.isfinite(steer)):
        return 0.0, 0.0
    lim = sanitize_max_speed(max_speed)
    return max(-lim, min(lim, speed)), steer


def button_pressed(buttons, index):
    """buttons[index] == 1. 범위 밖이면 False (잘못된 버튼 번호 = 안 누른 것으로)."""
    return 0 <= index < len(buttons) and int(buttons[index]) == 1


def decide(now, joy_time, pressed, cmd_time, joy_timeout=0.3, cmd_timeout=0.3):
    """통과 여부와 이유. 시간은 초 단위, 기록이 없으면 None.

    returns (pass_through: bool, reason: str)
      reason: 'ok' | 'released' | 'no_joy' | 'joy_stale' | 'no_cmd' | 'cmd_stale'
    """
    if joy_time is None:
        return False, 'no_joy'
    if now - joy_time > joy_timeout:
        return False, 'joy_stale'
    if not pressed:
        return False, 'released'
    if cmd_time is None:
        return False, 'no_cmd'
    if now - cmd_time > cmd_timeout:
        return False, 'cmd_stale'
    return True, 'ok'
