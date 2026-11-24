"""데드맨 판단 (ROS 없음 → pytest). deadman_gate 노드가 사용.

버튼을 누르고 있고(joy 메시지가 joy_timeout 안에 계속 오고), 자율주행 명령이 cmd_timeout 안이면 → 그 명령을 통과.
그 밖(버튼 뗌 / joy 끊김 / 명령 끊김 / 버튼 번호가 joy 범위 밖)은 → 정지(속도 0, 조향 0).
"""


def button_pressed(buttons, index):
    """buttons[index] == 1. 범위 밖이면 False (잘못된 버튼 번호 = 안 누른 것으로)."""
    return 0 <= index < len(buttons) and int(buttons[index]) == 1


def decide(now, joy_time, pressed, cmd_time, joy_timeout=0.5, cmd_timeout=0.3):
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
