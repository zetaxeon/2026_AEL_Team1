"""구간 전환 로직 (ROS 의존성 없음 → 단위 테스트 가능).

VISION(구간1, 카메라 차선) ↔ LIDAR(구간2, 파이프 벽/장애물) 판단.
양쪽 벽이 가까이 잡히는 스캔이 N번 연속 나오면 LIDAR로,
벽이 안 잡히는 스캔이 M번 연속 나오면 VISION으로 돌아간다 (히스테리시스).
"""

import math

VISION = 'VISION'
LIDAR = 'LIDAR'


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
                 return_needs_lane=False, lane_lost_needs_both=False):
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
        # (1205 통합 추가) True 면 LIDAR → VISION 복귀에 '카메라가 테이프를 다시 봄'이 꼭 필요
        # 12/5 실차: 덕트 폭 약 1.6 m 라 벽이 0.80~0.95 m 로 기준 0.8 근처 → 덕트 안에서 VISION 으로 돌아가 정지
        self.return_needs_lane = return_needs_lane
        self._hold_return = False   # 이 규칙으로 넘어가면, 양쪽 벽을 한 번 볼 때까지 VISION 복귀 안 함

    def update(self, left_dist, right_dist, lane_lost=False, lane_ok=False):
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
        if mode in (VISION, LIDAR):
            self.mode = mode
            self._walls_seen = 0
            self._walls_missing = 0
            self._hold_return = False
