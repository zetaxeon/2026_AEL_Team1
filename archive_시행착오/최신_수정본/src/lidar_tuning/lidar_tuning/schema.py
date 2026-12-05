"""A small, typed allowlist; never expose arbitrary ROS parameters."""
import hashlib
import json
import math


FIELDS = [
    dict(key='gate_max_speed', label='공통 속도 제한', unit='m/s', min=0.0, max=5.0, step=.05,
         group='속도', hint='RB 자율주행의 최종 속도 상한입니다. 최고속도와 이 값 중 낮은 값이 적용됩니다. LB 수동조작은 별도입니다.', preview=.5, gap=.5),
    dict(key='max_speed', label='최고속도', unit='m/s', min=0.0, max=5.0, step=.05,
         group='속도', hint='자율주행 명령의 속도 상한', preview=.6, gap=1.0),
    dict(key='min_speed', label='일반 감속 하한', unit='m/s', min=0.0, max=2.0, step=.05,
         group='속도', hint='일반 감속에만 적용돼요. 정지 판단 시에는 0이 됩니다.', preview=.3, gap=.5),
    dict(key='pp_lookahead_max', label='조향 계산 거리', unit='m', min=.5, max=4.0, step=.05,
         group='조향', hint='짧으면 민감하게, 길면 완만하게 조향합니다.', preview=1.0, gap=1.5),
    dict(key='max_steering_angle_deg', label='최대 조향각', unit='°', min=1., max=40., step=1.,
         group='조향', hint='알고리즘의 조향 명령 상한입니다. 실제 바퀴 각도와 서보 출력 제한은 별도입니다.', gap=18.),
    dict(key='max_steer_rate_deg', label='조향 변화 속도', unit='°/s', min=30., max=720., step=10.,
         group='조향', hint='핸들 명령을 바꾸는 최대 속도', preview=180., gap=360.),
    dict(key='front_slowdown_distance', label='전방 감속 시작 거리', unit='m', min=.8, max=5., step=.1,
         group='회피', hint='전방이 가까워질 때 이 거리부터 감속합니다.', preview=2.5, gap=2.5),
    dict(key='front_block_dist', label='코너 정면 벽 인식 거리', unit='m', min=.8, max=5., step=.1,
         group='조향', hint='정면의 수직 벽을 이 거리 안에서 막힌 방향으로 판단합니다. 늘리면 코너 출구를 더 일찍 선택할 수 있습니다.', gap=1.5),
    dict(key='footprint_margin', label='장애물 여유 거리', unit='m', min=.025, max=.24, step=.005,
         group='회피', hint='예측한 차량 외곽에 추가하는 충돌 검사 여유', preview=.035),
    dict(key='preview_distance', label='경로 예측 거리', unit='m', min=1., max=5., step=.1,
         group='회피', hint='앞으로 검사할 경로 길이. 늘리면 계산량도 증가합니다.', preview=2.4),
    dict(key='half_width', label='장애물 확장 반폭', unit='m', min=.16, max=.60, step=.005,
         group='회피', hint='차량 반폭을 포함한 장애물 확장 폭', gap=.20),
    dict(key='gap_threshold', label='틈으로 볼 최소 거리', unit='m', min=.5, max=5., step=.05,
         group='고급', hint='이 거리보다 먼 점이 이어지는 구간을 틈으로 봅니다.', preview=1., gap=1.),
    dict(key='side_slow_dist', label='측면 감속 거리', unit='m', min=.1, max=1., step=.025,
         group='고급', hint='차체 옆면과 장애물 사이 거리 기준', preview=.25, gap=.25),
    dict(key='max_fill_gap', label='짧은 누락 보간', unit='점', min=0, max=16, step=1, integer=True,
         group='고급', hint='연속으로 누락된 점을 보간할 최대 개수', preview=5, gap=5),
    dict(key='max_bridge', label='모서리 누락 연결', unit='점', min=1, max=60, step=1, integer=True,
         group='고급', hint='bridge 모드에서 비교할 누락 길이. 빈 공간을 보장하지 않습니다.', preview=30, gap=30),
    dict(key='use_gap_stability', label='틈 선택 안정화', unit='', boolean=True, stability=True,
         group='고급', hint='기존 틈 유지와 작은 반전 억제를 켜거나 끕니다.', gap=True),
    dict(key='gap_switch_width_ratio', label='틈 전환 폭 비율', unit='배', min=1., max=3., step=.05, stability=True,
         group='고급', hint='다른 틈이 이 비율보다 넓은 상태가 유지되면 전환합니다.', gap=1.35),
    dict(key='gap_switch_hold_s', label='틈 전환 확인 시간', unit='s', min=0., max=1., step=.05, stability=True,
         group='고급', hint='넓은 후보를 확인하는 시간. 기존 틈이 사라지면 즉시 새 틈을 고릅니다.', gap=.2),
    dict(key='gap_target_tau_s', label='목표점 완화 시간상수', unit='s', min=.01, max=1., step=.01, stability=True,
         group='고급', hint='클수록 현재 틈 안의 목표점이 천천히 이동합니다.', gap=.25),
    dict(key='gap_reverse_small_deg', label='작은 반전 판단 각도', unit='°', min=.5, max=45., step=.5, stability=True,
         group='고급', hint='이 각도 안의 반대 방향 후보는 이전 방향의 틈도 충분할 때만 확인 시간을 둡니다.', gap=15.),
    dict(key='gap_reverse_confirm_s', label='작은 반전 확인 시간', unit='s', min=0., max=.5, step=.01, stability=True,
         group='고급', hint='작은 반대 방향 전환을 확인하는 시간. 반대쪽만 유효하면 기다리지 않습니다.', gap=.3),
    dict(key='gap_straight_release_s', label='직진 후 방향 기억 해제', unit='s', min=0., max=2., step=.05, stability=True,
         group='고급', hint='목표 방향이 ±6° 안에 연속으로 머물면 예전 코너의 방향 기억을 해제합니다.', gap=.3),
    dict(key='corner_entry_speed', label='코너 진입 속도', unit='m/s', min=.1, max=1., step=.025,
         group='코너 진입', hint='바깥쪽 준비와 회전 중 사용하는 명령 속도 상한', gap=.35),
    dict(key='corner_detect_distance', label='코너 준비 인식 거리', unit='m', min=1.6, max=5., step=.1,
         group='코너 진입', hint='정면 벽과 출구가 확인되면 이 거리 안에서 준비합니다.', gap=2.8),
    dict(key='corner_turn_distance', label='회전 진입 거리', unit='m', min=.6, max=3., step=.05,
         group='코너 진입', hint='이 거리 안에서 예측 회전 경로가 확보되면 회전합니다.', gap=1.5),
    dict(key='corner_outside_offset', label='바깥쪽 준비 이동량', unit='m', min=0., max=.4, step=.01,
         group='코너 진입', hint='코너 전에 바깥쪽으로 잡는 목표 이동량의 상한', gap=.2),
    dict(key='corner_lookahead', label='코너 조향 계산 거리', unit='m', min=.5, max=2.4, step=.05,
         group='코너 진입', hint='준비 단계와 회전 출구에서 사용하는 조향 계산 거리', gap=.85),
]


def fields_for(kind):
    if kind not in ('preview', 'gap'):
        raise ValueError('지원하지 않는 주행기입니다.')
    return [{k: v for k, v in f.items() if k not in ('preview', 'gap')}
            for f in FIELDS if kind in f]


def defaults(kind):
    return {f['key']: f[kind] for f in FIELDS if kind in f}


def revision(node, values):
    raw = json.dumps([node, values], sort_keys=True, allow_nan=False).encode()
    return hashlib.sha256(raw).hexdigest()[:20]


def valid_field_value(field, value):
    if field.get('boolean'):
        return isinstance(value, bool)
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def values_match(actual, expected):
    if isinstance(actual, bool) or isinstance(expected, bool):
        return isinstance(actual, bool) and isinstance(expected, bool) and actual == expected
    return math.isclose(actual, expected, abs_tol=1e-6)


def validate(kind, current, changes):
    if not isinstance(changes, dict) or not changes:
        raise ValueError('변경할 값을 선택해 주세요.')
    allowed = {f['key']: f for f in fields_for(kind)}
    merged = dict(current)
    for key, value in changes.items():
        if key not in allowed or key not in current:
            raise ValueError(f'변경할 수 없는 항목: {key}')
        f = allowed[key]
        if not valid_field_value(f, value):
            if f.get('boolean'):
                raise ValueError(f'{f["label"]}: 켜기/끄기 값을 선택해 주세요.')
            raise ValueError(f'{f["label"]}: 유한한 숫자를 입력해 주세요.')
        if f.get('boolean'):
            merged[key] = value
            continue
        if f.get('integer') and int(value) != value:
            raise ValueError(f'{f["label"]}: 정수가 필요합니다.')
        if not f['min'] <= value <= f['max']:
            raise ValueError(f'{f["label"]}: {f["min"]}~{f["max"]} {f["unit"]} 범위입니다.')
        merged[key] = int(value) if f.get('integer') else float(value)
    if merged['min_speed'] > merged['max_speed']:
        raise ValueError('감속 하한은 최고속도보다 클 수 없습니다. 두 값을 함께 바꿔 주세요.')
    if ('corner_detect_distance' in merged and 'corner_turn_distance' in merged
            and merged['corner_detect_distance'] <= merged['corner_turn_distance']):
        raise ValueError('코너 준비 인식 거리는 회전 진입 거리보다 커야 합니다.')
    return merged
