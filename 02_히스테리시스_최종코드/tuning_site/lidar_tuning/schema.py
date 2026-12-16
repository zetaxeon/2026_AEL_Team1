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
    dict(key='max_accel', label='라이다 가속도', unit='m/s²', min=0.0, max=6.0, step=.1,
         group='속도', hint='라이다 구간 가속 상한입니다. 0이면 제한 없고, 감속·정지는 즉시 반영됩니다.', gap=0.0),
    dict(key='pp_lookahead_max', label='조향 계산 거리', unit='m', min=.5, max=4.0, step=.05,
         group='조향', hint='짧으면 민감하게, 길면 완만하게 조향합니다.', preview=1.0, gap=1.5),
    dict(key='max_steering_angle_deg', label='최대 조향각', unit='°', min=1., max=40., step=1.,
         group='조향', hint='알고리즘의 조향 명령 상한입니다. 실제 바퀴 각도와 서보 출력 제한은 별도입니다.', gap=18.),
    dict(key='max_steer_rate_deg', label='조향 변화 속도', unit='°/s', min=30., max=720., step=10.,
         group='조향', hint='핸들 명령을 바꾸는 최대 속도', preview=180., gap=360.),
    dict(key='gap_target_tau_s', label='목표 방향 완화 시간', unit='s', min=.02, max=.50, step=.01,
         group='조향', hint='작을수록 코너 탈출·회피 반응이 빠르고, 클수록 직선이 부드럽습니다. (V2/통합본 전용)', gap=.25),
    dict(key='front_slowdown_distance', label='전방 감속 시작 거리', unit='m', min=.8, max=5., step=.1,
         group='회피', hint='전방이 가까워질 때 이 거리부터 감속합니다.', preview=2.5, gap=2.5),
    dict(key='front_stop_distance', label='전방 감속 끝점', unit='m', min=.4, max=2.0, step=.1,
         group='회피', hint='정면 거리가 이 값 이하가 되면 일반 감속 하한(min_speed)까지 감속합니다.', gap=.7),
    dict(key='gap_threshold_ratio', label='상대 틈 비율 (relative)', unit='배', min=.40, max=.90, step=.05,
         group='회피', hint='보이는 최대 거리의 이 비율 이상을 틈으로 판단합니다. 높을수록 장애물을 멀리서 회피합니다.', gap=.75),
    dict(key='min_gap_width', label='최소 통과 틈 폭', unit='m', min=.05, max=.50, step=.01,
         group='회피', hint='확장 후 남은 틈의 최소 실제 폭입니다. half_width와 합쳐서 통과 가능 폭이 결정됩니다.', gap=.12),
    dict(key='front_block_dist', label='코너 정면 벽 인식 거리', unit='m', min=.8, max=5., step=.1,
         group='조향', hint='정면의 수직 벽을 이 거리 안에서 막힌 방향으로 판단합니다. 늘리면 코너 출구를 더 일찍 선택할 수 있습니다.', gap=1.5),
    dict(key='footprint_margin', label='장애물 여유 거리', unit='m', min=.025, max=.24, step=.005,
         group='회피', hint='예측한 차량 외곽에 추가하는 충돌 검사 여유', preview=.035),
    dict(key='preview_distance', label='경로 예측 거리', unit='m', min=1., max=5., step=.1,
         group='회피', hint='앞으로 검사할 경로 길이. 늘리면 계산량도 증가합니다.', preview=2.4),
    dict(key='half_width', label='장애물 확장 반폭', unit='m', min=.14, max=.60, step=.005,
         group='회피', hint='차량 반폭을 포함한 장애물 확장 폭', gap=.20),
    dict(key='gap_threshold', label='틈으로 볼 최소 거리', unit='m', min=.5, max=5., step=.05,
         group='고급', hint='이 거리보다 먼 점이 이어지는 구간을 틈으로 봅니다.', preview=1.),
    dict(key='side_slow_dist', label='측면 감속 거리', unit='m', min=.1, max=1., step=.025,
         group='고급', hint='차체 옆면과 장애물 사이 거리 기준', preview=.25, gap=.25),
    dict(key='max_fill_gap', label='짧은 누락 보간', unit='점', min=0, max=16, step=1, integer=True,
         group='고급', hint='연속으로 누락된 점을 보간할 최대 개수', preview=5),
    dict(key='max_bridge', label='모서리 누락 연결', unit='점', min=1, max=60, step=1, integer=True,
         group='고급', hint='bridge 모드에서 비교할 누락 길이. 빈 공간을 보장하지 않습니다.', preview=30),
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


MULTISTAGE_FIELDS = [
    dict(key='gate_max_speed',label='공통 속도 제한',unit='m/s',min=0.,max=3.5,step=.05,group='속도',hint='RB gate의 상한입니다. 주행기 자체 상한도 함께 적용됩니다.',default=1.),
    dict(key='autonomy_speed_cap',label='주행기 속도 상한',unit='m/s',min=0.,max=3.5,step=.05,group='속도',hint='2단계 주행기의 출력 제한. 기본1m/s입니다.',default=1.),
    dict(key='max_speed',label='계획기 최고속도',unit='m/s',min=0.,max=5.,step=.05,group='속도',hint='실제 출력은 주행기·공통·코너 제한 중 해당하는 낮은 값으로 제한됩니다.',default=4.),
    dict(key='corner_speed_cap',label='주행기 코너 상한',unit='m/s',min=.1,max=1.8,step=.05,group='속도',hint='조향 추정3도 초과에서 적용되는 상한입니다.',default=1.),
    dict(key='max_steering_angle_deg',label='최대 조향 명령',unit='°',min=1.,max=20.,step=1.,group='조향',hint='실험 버전은 명목20도 이내입니다. 실측 바퀴 각도와 다릅니다.',default=20.),
    dict(key='pp_lookahead_max',label='기본 목표 조향 거리',unit='m',min=.5,max=4.,step=.05,group='조향',hint='원호 후보의 기본 목표를 계산하는 거리입니다.',default=1.3),
    dict(key='guard_margin',label='차체 경로 여유',unit='m',min=.025,max=.2,step=.005,group='회피',hint='예측 차체 외곽과 점 사이의 여유. 장애물 확장 반폭과 다른 값입니다.',default=.035),
    dict(key='guard_horizon',label='원호 예측 거리',unit='m',min=1.,max=5.,step=.1,group='회피',hint='길게 예측하면 계산량이 늘어납니다.',default=3.),
    dict(key='guard_switch_distance',label='복귀 조향 전환 거리',unit='m',min=.3,max=3.,step=.1,group='회피',hint='첫 조향에서 두 번째 조향으로 전환하는 예측 거리입니다.',default=1.2),
    dict(key='speed_feedback_scale',label='속도 피드백 환산',unit='배',min=.5,max=2.,step=.05,group='고급',hint='abs(odom 속도)에 곱합니다. 기본1.3은 기록 기반 가정입니다.',default=1.3),
]


def fields_for(kind):
    if kind == 'multistage':
        return [{k:v for k,v in f.items() if k!='default'} for f in MULTISTAGE_FIELDS]
    if kind not in ('preview', 'gap'):
        raise ValueError('지원하지 않는 주행기입니다.')
    return [{k: v for k, v in f.items() if k not in ('preview', 'gap')}
            for f in FIELDS if kind in f]


def defaults(kind):
    if kind == 'multistage':return {f['key']:f['default'] for f in MULTISTAGE_FIELDS}
    return {f['key']: f[kind] for f in FIELDS if kind in f}


def revision(node, values):
    raw = json.dumps([node, values], sort_keys=True, allow_nan=False).encode()
    return hashlib.sha256(raw).hexdigest()[:20]


def validate(kind, current, changes):
    if not isinstance(changes, dict) or not changes:
        raise ValueError('변경할 값을 선택해 주세요.')
    allowed = {f['key']: f for f in fields_for(kind)}
    merged = dict(current)
    for key, value in changes.items():
        if key not in allowed or key not in current:
            raise ValueError(f'변경할 수 없는 항목: {key}')
        f = allowed[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{f["label"]}: 유한한 숫자를 입력해 주세요.')
        if f.get('integer') and int(value) != value:
            raise ValueError(f'{f["label"]}: 정수가 필요합니다.')
        if not f['min'] <= value <= f['max']:
            raise ValueError(f'{f["label"]}: {f["min"]}~{f["max"]} {f["unit"]} 범위입니다.')
        merged[key] = int(value) if f.get('integer') else float(value)
    if 'front_slowdown_distance' in merged and 'front_stop_distance' in merged and merged['front_slowdown_distance'] <= merged['front_stop_distance']:
        raise ValueError('전방 감속 시작 거리는 감속 끝점보다 커야 합니다.')
    if 'min_speed' in merged and merged['min_speed'] > merged['max_speed']:
        raise ValueError('감속 하한은 최고속도보다 클 수 없습니다. 두 값을 함께 바꿔 주세요.')
    if ('corner_detect_distance' in merged and 'corner_turn_distance' in merged
            and merged['corner_detect_distance'] <= merged['corner_turn_distance']):
        raise ValueError('코너 준비 인식 거리는 회전 진입 거리보다 커야 합니다.')
    if kind=='multistage' and merged['guard_switch_distance']>=merged['guard_horizon']:
        raise ValueError('복귀 전환 거리는 원호 예측 거리보다 짧아야 합니다.')
    return merged
