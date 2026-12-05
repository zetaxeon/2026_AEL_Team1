"""구간 전환 로직 (ROS 의존성 없음 → 단위 테스트 가능).

VISION(구간1, 카메라 차선) ↔ LIDAR(구간2, 파이프 벽/장애물) 판단.
양쪽 벽이 가까이 잡히는 스캔이 N번 연속 나오면 LIDAR로,
벽이 안 잡히는 스캔이 M번 연속 나오면 VISION으로 돌아간다 (히스테리시스).
"""

import math

VISION = 'VISION'
LIDAR = 'LIDAR'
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
                 exit_clear_dist=0.0, exit_clear_count=3, exit_open_dist=0.0):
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
        if mode in (VISION, LIDAR, EXIT):
            self.mode = mode
            self._walls_seen = 0
            self._walls_missing = 0
            self._hold_return = False
            self._clear = 0
            self._after_exit = False
