"""구간 전환 로직 (ROS 의존성 없음 → 단위 테스트 가능).

VISION(구간1, 카메라 차선) ↔ LIDAR(구간2, 파이프 벽/장애물) 판단.
양쪽 벽이 가까이 잡히는 스캔이 N번 연속 나오면 LIDAR로,
벽이 안 잡히는 스캔이 M번 연속 나오면 VISION으로 돌아간다 (히스테리시스).
"""

import math

VISION = 'VISION'
LIDAR = 'LIDAR'
APPROACH = 'APPROACH'  # (1205 통합 추가) 테이프를 놓쳤고 근처에 덕트 벽: 천천히 직진하며 통로 안에 들어가기를 기다림
EXIT = 'EXIT'      # (1205 통합 추가) 덕트를 막 나옴: 직진하며 카메라가 테이프를 잡기를 기다림


def sector_min(ranges, angle_min, angle_increment, center_deg, half_width_deg,
               range_min=0.05, range_max=30.0, fov_half_deg=None):
    """center_deg ± half_width_deg 구간에서 유효한 최소 거리. 유효값 없으면 inf.
    fov_half_deg: ±이 각도 밖은 안 봄 (TEA ±180° 의 차 뒤 부품 차단). None 이면 제한 없음."""
    n = len(ranges)
    lo = math.radians(center_deg - half_width_deg)
    hi = math.radians(center_deg + half_width_deg)
    if fov_half_deg is not None:
        lo = max(lo, -math.radians(fov_half_deg))
        hi = min(hi, math.radians(fov_half_deg))
        if hi < lo:
            return math.inf
    i0 = max(0, int(math.ceil((lo - angle_min) / angle_increment)))
    i1 = min(n - 1, int(math.floor((hi - angle_min) / angle_increment)))
    best = math.inf
    for r in ranges[i0:i1 + 1]:
        if math.isfinite(r) and range_min <= r <= range_max and r < best:
            best = r
    return best


class SectionSwitcher:
    def __init__(self, wall_dist_thresh=0.8, enter_count=5, exit_count=10,
                 allow_return=True, initial=VISION, lane_lost_wall_dist=0.0,
                 return_needs_lane=False, lane_lost_needs_both=False,
                 exit_clear_dist=0.0, exit_clear_count=3, exit_open_dist=0.0, approach_wall_dist=0.0):
        self.wall_dist_thresh = wall_dist_thresh
        self.enter_count = enter_count
        self.exit_count = exit_count
        self.allow_return = allow_return
        self.mode = initial
        self._walls_seen = 0
        self._walls_missing = 0
        # (1205 통합 추가) 카메라가 테이프를 놓쳤고 한쪽 벽이라도 이 거리 안이면 바로 LIDAR. 0 = 끔
        # 덕트 입구가 깔때기라 양쪽 벽 조건(wall_dist_thresh)은 한참 들어가야 맞음 → 그 전에 카메라가 섬
        self.lane_lost_wall_dist = lane_lost_wall_dist
        # True 면 놓침 전환에 양쪽 벽이 다 lane_lost_wall_dist 안이어야 함 (깔때기 밖에서 넘기면 라이다가 바깥 빈 바닥으로 감, 12/5)
        self.lane_lost_needs_both = lane_lost_needs_both
        # (1205 통합 추가) LIDAR 에서 좌우 벽이 둘 다 이 거리보다 멀게 exit_clear_count 스캔 → EXIT. 0 = 끔
        # 12/5: 덕트를 나오는 순간 gap_follow 가 트인 바깥으로 −17° 꺾어 테이프 밖으로 나감 → 출구에서는 직진으로 넘김
        self.exit_clear_dist = exit_clear_dist; self.exit_clear_count = exit_clear_count; self._clear = 0
        # 한쪽만 이 거리보다 멀어도 출구 (12/5: 출구 깔때기는 오른쪽이 먼저 3 m+ 로 트이고 왼쪽 덕트는 0.6 m 로 남음,
        #  그 0.4 s 동안 라이다가 오른쪽으로 꺾음. 덕트 안 3번 통과 기록에서 한쪽 > 2.0 m 는 출구에서만). 0 = 끔
        self.exit_open_dist = exit_open_dist
        # 카메라가 테이프를 놓쳤고 좌/우 한쪽 벽이라도 이 안이면 APPROACH (방향·코너와 상관없이 바로). 0 = 끔
        self.approach_wall_dist = approach_wall_dist
        self._after_exit = False   # EXIT → VISION 직후: 카메라가 1 s 계속 볼 때까지 놓치면 다시 EXIT (출구에서 잠깐 잡았다 놓침)
        # (1205 통합 추가) True 면 LIDAR → VISION 복귀에 '카메라가 테이프를 다시 봄'이 꼭 필요
        # 12/5 실차: 덕트 폭 약 1.6 m 라 벽이 0.80~0.95 m 로 기준 0.8 근처 → 덕트 안에서 VISION 으로 돌아가 정지
        self.return_needs_lane = return_needs_lane
        self._hold_return = False   # 이 규칙으로 넘어가면, 양쪽 벽을 한 번 볼 때까지 VISION 복귀 안 함

    def update(self, left_dist, right_dist, lane_lost=False, lane_ok=False, lane_seen=False):
        """스캔 1개마다 호출. 현재 모드를 반환. lane_lost = 카메라가 테이프를 놓친 상태가 이어짐"""
        both_walls = (left_dist < self.wall_dist_thresh
                      and right_dist < self.wall_dist_thresh)
        if both_walls:
            self._walls_seen += 1
            self._walls_missing = 0
        else:
            self._walls_missing += 1
            self._walls_seen = 0

        if both_walls:
            self._hold_return = False
        clear = ((self.exit_clear_dist > 0.0 and min(left_dist, right_dist) > self.exit_clear_dist)
                 or (self.exit_open_dist > 0.0 and max(left_dist, right_dist) > self.exit_open_dist))
        self._clear = self._clear + 1 if clear else 0
        if self.mode == EXIT:
            if lane_seen:                                   # 카메라가 테이프를 잡음 → 카메라
                self.mode = VISION; self._after_exit = True
            elif self._walls_seen >= self.enter_count:      # 아직 덕트 → 라이다
                self.mode = LIDAR
            return self.mode
        if self.mode == APPROACH:
            if max(left_dist, right_dist) < self.lane_lost_wall_dist:   # 통로 안 → 라이다
                self.mode = LIDAR; self._hold_return = True; self._walls_missing = 0
            elif lane_seen:                                 # 테이프가 다시 보임 → 카메라
                self.mode = VISION
            return self.mode
        if self.mode == VISION and self._after_exit:
            if lane_ok:                                     # 1 s 계속 봄 → 출구 끝
                self._after_exit = False
            elif lane_lost:                                 # 또 놓침 → 다시 직진
                self.mode = EXIT
                return self.mode
        if self.mode == LIDAR and self._clear >= self.exit_clear_count:
            self.mode = EXIT
            return self.mode
        if self.mode == VISION and self._walls_seen >= self.enter_count:
            self.mode = LIDAR
        elif (self.mode == VISION and lane_lost and self.approach_wall_dist > 0.0
              and max(left_dist, right_dist) >= self.lane_lost_wall_dist
              and min(left_dist, right_dist) < self.approach_wall_dist):
            self.mode = APPROACH
        elif (self.mode == VISION and lane_lost and self.lane_lost_wall_dist > 0.0
              and (max(left_dist, right_dist) if self.lane_lost_needs_both else min(left_dist, right_dist))
              < self.lane_lost_wall_dist):
            self.mode = LIDAR
            self._hold_return = True
            self._walls_missing = 0
        elif (self.mode == LIDAR and self.allow_return and (not self._hold_return or lane_ok)
              and (lane_ok or not self.return_needs_lane)
              and self._walls_missing >= self.exit_count):
            self.mode = VISION
        return self.mode

    def force(self, mode):
        """수동 전환 (/mode_override 토픽용)."""
        if mode in (VISION, LIDAR, EXIT, APPROACH):
            self.mode = mode
            self._walls_seen = 0
            self._walls_missing = 0
            self._hold_return = False
            self._clear = 0
            self._after_exit = False


class ScoreSwitcher:
    """신뢰도 점수 + 0.2초 히스테리시스 기반 VISION ↔ LIDAR 전환기.

    - 카메라(VISION)와 라이다(LIDAR)를 동시에 평가해 0~100 점수를 산출.
    - 상대 점수가 현재 모드보다 score_margin 이상 높게 score_hold_s(기본 0.2초) 연속 유지될 때만 전환.
    - 출입구 채터링과 한쪽 센서 유실 시 정지(멈춤) 현상을 동시에 방지.
    """

    def __init__(self, initial=VISION, hold_s=0.2, margin=10.0,
                 duct_both_dist=2.0, funnel_both_dist=2.3, one_wall_dist=1.30,
                 duct_cam_penalty_dist=2.0, min_stay_s=1.0):
        self.mode = initial if initial in (VISION, LIDAR) else VISION
        self.hold_s = float(hold_s)
        self.margin = float(margin)
        self.duct_both_dist = float(duct_both_dist)
        self.funnel_both_dist = float(funnel_both_dist)
        self.one_wall_dist = float(one_wall_dist)
        self.duct_cam_penalty_dist = float(duct_cam_penalty_dist)
        self.min_stay_s = float(min_stay_s)
        self._challenger = None
        self._challenger_since = None
        self._last_switch_t = None
        self.last_scores = {VISION: 0.0, LIDAR: 0.0}
        self.last_hold_s = 0.0

    def compute_scores(self, left_dist, right_dist, cam_status=None, cam_fresh=False,
                       cam_ok_dur=0.0, vision_cmd_fresh=False, vision_cmd_speed=0.0,
                       lidar_cmd_fresh=False, fwd_left_dist=None, fwd_right_dist=None,
                       front_dist=None):
        mx = max(left_dist, right_dist)
        mn = min(left_dist, right_dist)
        has_fwd = (fwd_left_dist is not None and fwd_right_dist is not None)
        fwd_l = fwd_left_dist if has_fwd else 0.0
        fwd_r = fwd_right_dist if has_fwd else 0.0
        fwd_mn = min(fwd_l, fwd_r) if has_fwd else 99.0
        # 전방 대각선 양쪽이 모두 < 2.0m면 아직 검은 덕트 내부 (출구 기둥/뒷벽은 2.5m 이상이라 방해 안 됨)
        fwd_both_closed = has_fwd and (fwd_l < 2.0 and fwd_r < 2.0)
        # 단일 테이프 탈출용 대각선 열림: 정면이 2.0m 이상 열려 있을 때만 유효 (덕트 안 코너/장애물 앞 오전환 차단)
        single_front_ok = (front_dist is None or front_dist > 2.0)
        diag_open = has_fwd and ((fwd_l > 3.5) or (fwd_r > 3.1)) and single_front_ok
        both_lane = (cam_fresh and cam_status == 'ok_both' and cam_ok_dur >= 0.2 and vision_cmd_fresh and vision_cmd_speed > 0.05)
        if self.mode == LIDAR:
            in_duct = fwd_both_closed or ((mx < 2.0) and (not diag_open) and (not both_lane))
        else:
            in_duct = (mx < 1.05) and (not diag_open) and (not both_lane)

        # 1) 카메라 신뢰도 점수 (기본 +10점, 0 ~ 100)
        v_score = 10.0
        if cam_fresh and cam_status and vision_cmd_fresh and vision_cmd_speed > 0.01:
            if cam_status == 'ok_both':
                v_score = 95.0
            elif cam_status in ('ok_left', 'ok_right') or cam_status.startswith('ok'):
                v_score = 75.0
            if v_score > 10.0 and cam_ok_dur >= 0.2:
                v_score = min(100.0, v_score + 15.0)
        # 덕트 내부일 때만 카메라 오인 감점
        if in_duct:
            v_score = max(0.0, v_score - 55.0)

        # 2) 라이다 통로 점수 (0 ~ 100)
        # 양쪽 모두 정측면/전방대각선 중 가까운 벽이 1.6m 이내일 때만 덕트 깔때기 진입으로 인정
        # (한쪽이 1.6m+ 트인 비전 구간에서의 1초 튐 차단 + CCW 입구 조기 전환 동시 해결)
        left_near = min(left_dist, fwd_l) if has_fwd else left_dist
        right_near = min(right_dist, fwd_r) if has_fwd else right_dist
        funnel_near = (max(left_near, right_near) < 1.6)
        l_score = 0.0
        if lidar_cmd_fresh:
            if in_duct:
                l_score = 95.0      # 덕트 내부 확실
            elif (self.mode == LIDAR or funnel_near) and (mn < self.one_wall_dist or fwd_mn < self.one_wall_dist):
                l_score = 45.0      # 양쪽 모두 1.6m 이내 덕트 입구 깔때기 진입 시 라이다 승계
            else:
                l_score = 0.0       # 한쪽이라도 트인 바닥에서는 라이다 0점 (비전 1초 튐 방지)
        return round(v_score, 1), round(l_score, 1)

    def update(self, now_s, left_dist, right_dist, cam_status=None, cam_fresh=False,
               cam_ok_dur=0.0, vision_cmd_fresh=False, vision_cmd_speed=0.0,
               lidar_cmd_fresh=False, fwd_left_dist=None, fwd_right_dist=None,
               lidar_cmd_speed=None, front_dist=None):
        v_score, l_score = self.compute_scores(
            left_dist, right_dist, cam_status=cam_status, cam_fresh=cam_fresh,
            cam_ok_dur=cam_ok_dur, vision_cmd_fresh=vision_cmd_fresh,
            vision_cmd_speed=vision_cmd_speed, lidar_cmd_fresh=lidar_cmd_fresh,
            fwd_left_dist=fwd_left_dist, fwd_right_dist=fwd_right_dist,
            front_dist=front_dist,
        )
        self.last_scores = {VISION: v_score, LIDAR: l_score}

        # 전환 후 최소 유지 시간(min_stay_s=1.0초) 동안은 반대 모드로 재전환 금지
        if self._last_switch_t is not None and (now_s - self._last_switch_t) < self.min_stay_s:
            self._challenger = None
            self._challenger_since = None
            self.last_hold_s = 0.0
            return self.mode

        other = LIDAR if self.mode == VISION else VISION
        cur_score = self.last_scores[self.mode]
        other_score = self.last_scores[other]

        # 출구 전환 (정측면 ±90° 제거):
        # 1) 양쪽 노란 선(ok_both) 0.2s 이상 확보 -> 라이다 거리 무관 즉시 VISION
        # 2) 한쪽 선(ok_left/ok_right) 0.4s 이상 + 전방 대각선 열림(fL > 3.5m 또는 fR > 3.1m) -> 즉시 VISION
        has_fwd = (fwd_left_dist is not None and fwd_right_dist is not None)
        fwd_l = fwd_left_dist if has_fwd else 0.0
        fwd_r = fwd_right_dist if has_fwd else 0.0
        fwd_both_closed = has_fwd and (fwd_l < 2.0 and fwd_r < 2.0)
        diag_open = has_fwd and ((fwd_l > 3.5) or (fwd_r > 3.1))
        front_ok = (front_dist is None or front_dist > 0.6)
        single_front_ok = (front_dist is None or front_dist > 2.0)
        both_exit = (cam_status == 'ok_both' and cam_ok_dur >= 0.2 and front_ok and (not fwd_both_closed))
        single_exit = (cam_ok_dur >= 0.4 and diag_open and single_front_ok)
        if (self.mode == LIDAR and cam_fresh
                and vision_cmd_fresh and vision_cmd_speed > 0.05
                and (both_exit or single_exit)):
            self.mode = VISION
            self._last_switch_t = now_s
            self._challenger = None
            self._challenger_since = None
            self.last_hold_s = 0.0
            return self.mode

        # CCW 덕트 입구 조기 전환: 카메라 LOST + 양쪽 모두 1.6m 이내 + 한쪽 0.8m 이내 근접 시 0.2초 대기 없이 즉시 LIDAR
        left_near = min(left_dist, fwd_l) if has_fwd else left_dist
        right_near = min(right_dist, fwd_r) if has_fwd else right_dist
        if (self.mode == VISION and lidar_cmd_fresh and v_score <= 10.0
                and max(left_near, right_near) < 1.6 and min(left_near, right_near) < 0.8):
            self.mode = LIDAR
            self._last_switch_t = now_s
            self._challenger = None
            self._challenger_since = None
            self.last_hold_s = 0.0
            return self.mode

        # 상대 점수가 margin 이상 높으면 전환 대기 타이머 가동 (0.2초 유지 시 전환)
        if other_score >= cur_score + self.margin:
            if self._challenger != other:
                self._challenger = other
                self._challenger_since = now_s
            held = max(0.0, now_s - self._challenger_since)
            self.last_hold_s = round(held, 3)
            if held >= self.hold_s:
                self.mode = other
                self._last_switch_t = now_s
                self._challenger = None
                self._challenger_since = None
                self.last_hold_s = 0.0
        else:
            self._challenger = None
            self._challenger_since = None
            self.last_hold_s = 0.0
        return self.mode

    def force(self, mode, now_s=None):
        if mode in (VISION, LIDAR):
            self.mode = mode
            if now_s is not None:
                self._last_switch_t = now_s
            self._challenger = None
            self._challenger_since = None
            self.last_hold_s = 0.0
