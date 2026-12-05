"""대회 트랙 근사 모델 (시뮬 전용) — 맵 생성과 자동 평가가 같이 쓴다.

닫힌 타원형(stadium) 트랙, 반시계 방향 주행.
  - 중심선: 직선 2개(길이 L) + 반원 2개(중심선 반지름 R)
  - 레이아웃 기준: 수업 공지 261119_미션및운영일정공지.pdf 5쪽 트랙 그림 (치수는 미공개 → 가정)
  - 원점 (0,0) = 트랙 중앙. 아래 직선 y=-R 에서 +x 방향으로 출발.
  - 트랙 좌표 (s, off):
      s   = 중심선 따라 진행 거리 [m], 아래 직선 왼쪽 끝(-L/2, -R)이 0, 반시계로 증가
      off = 중심선에서 바깥쪽(+) / 안쪽(-) 거리 [m]. 반시계라 바깥 = 차 기준 오른쪽.

s 구간:
  [0, L)                 아래 직선 (+x 방향)
  [L, L+πR)              오른쪽 반원
  [L+πR, 2L+πR)          위 직선 (-x 방향)
  [2L+πR, 2L+2πR)        왼쪽 반원
"""

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Box:
    s: float            # 상자 중심의 진행 거리 [m]
    side: str           # 'outer'(차 기준 오른쪽 벽) / 'inner'(왼쪽 벽)
    length: float = 0.40   # 진행 방향 길이 [m]
    block: float = 0.5     # 통로 폭 중 막는 비율


@dataclass
class Track:
    width: float = 1.0          # 통로 폭 (벽 안쪽면 사이) [m]
    L: float = 6.0              # 직선 길이 [m]
    R: float = 1.5              # 반원 중심선 반지름 [m]
    wall_t: float = 0.10        # 덕트 벽 두께 [m]
    break_frac: float = 0.25    # 벽이 없는 구간(카메라 구간) 길이 / 전체 둘레
    break_start: float = None   # 카메라 구간 시작 s. None 이면 아래 직선 가운데 (L/2)
    room_margin: float = 1.5    # 트랙 바깥 실내 벽까지 여유 [m]
    boxes: list = field(default_factory=list)

    @property
    def perimeter(self):
        return 2 * self.L + 2 * np.pi * self.R

    @property
    def break_range(self):
        """벽이 없는 s 구간 = 카메라 구간 (공지 11/19 트랙 그림: 아래 직선 뒤쪽 절반 ~ 오른쪽 반원 앞부분).

        이 구간에서는 안쪽·바깥 덕트가 둘 다 없다 (인필드도 열려 있음).
        """
        b0 = self.L / 2 if self.break_start is None else self.break_start
        return b0, b0 + self.break_frac * self.perimeter

    # ── 좌표 변환 ──
    def to_track(self, x, y):
        """월드 (x, y) → (s, off). 배열 가능."""
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        L, R = self.L, self.R
        h = L / 2
        s = np.empty(np.broadcast(x, y).shape)
        off = np.empty_like(s)
        x, y = np.broadcast_to(x, s.shape), np.broadcast_to(y, s.shape)

        right = x > h
        left = x < -h
        mid = ~right & ~left
        bottom = mid & (y < 0)
        top = mid & (y >= 0)

        s[bottom] = x[bottom] + h
        off[bottom] = -y[bottom] - R
        s[top] = L + np.pi * R + (h - x[top])
        off[top] = y[top] - R

        phi = np.arctan2(y[right], x[right] - h)                 # -π/2 .. π/2
        s[right] = L + R * (phi + np.pi / 2)
        off[right] = np.hypot(x[right] - h, y[right]) - R

        phi = np.mod(np.arctan2(y[left], x[left] + h), 2 * np.pi)  # π/2 .. 3π/2
        s[left] = 2 * L + np.pi * R + R * (phi - np.pi / 2)
        off[left] = np.hypot(x[left] + h, y[left]) - R
        return s, off

    def to_world(self, s, off=0.0):
        """(s, off) → (x, y, 진행방향 yaw)."""
        L, R, h = self.L, self.R, self.L / 2
        s = float(np.mod(s, self.perimeter))
        if s < L:
            return -h + s, -R - off, 0.0
        if s < L + np.pi * R:
            a = (s - L) / R - np.pi / 2
            r = R + off
            return h + r * np.cos(a), r * np.sin(a), a + np.pi / 2
        if s < 2 * L + np.pi * R:
            d = s - L - np.pi * R
            return h - d, R + off, np.pi
        a = (s - 2 * L - np.pi * R) / R + np.pi / 2
        r = R + off
        return -h + r * np.cos(a), r * np.sin(a), a + np.pi / 2

    def bounds(self):
        ext = self.R + self.width / 2 + self.wall_t + self.room_margin
        return (-self.L / 2 - ext, self.L / 2 + ext, -ext, ext)

    # ── 점유 격자 ──
    def occupancy(self, res):
        """True = 장애물. (img, origin_x, origin_y). img[0] 이 가장 위(y 최대)."""
        x0, x1, y0, y1 = self.bounds()
        pad = 0.2
        x0, x1, y0, y1 = x0 - pad, x1 + pad, y0 - pad, y1 + pad
        w = int(np.ceil((x1 - x0) / res))
        h = int(np.ceil((y1 - y0) / res))
        xs = x0 + (np.arange(w) + 0.5) * res
        ys = y0 + (np.arange(h)[::-1] + 0.5) * res
        X, Y = np.meshgrid(xs, ys)
        s, off = self.to_track(X, Y)
        hw = self.width / 2

        wall = (np.abs(off) >= hw) & (np.abs(off) <= hw + self.wall_t)
        b0, b1 = self.break_range
        wall &= ~((s >= b0) & (s <= b1))

        for b in self.boxes:
            ds = np.mod(s - b.s + self.perimeter / 2, self.perimeter) - self.perimeter / 2
            along = np.abs(ds) <= b.length / 2
            depth = self.width * b.block
            if b.side == 'outer':
                across = (off <= hw) & (off >= hw - depth)
            else:
                across = (off >= -hw) & (off <= -hw + depth)
            wall |= along & across

        # 실내 벽 (방 경계)
        rx0, rx1, ry0, ry1 = self.bounds()
        t = self.wall_t
        room = ((X <= rx0 + t) | (X >= rx1 - t) | (Y <= ry0 + t) | (Y >= ry1 - t))
        return wall | room, x0, y0


CAR_WIDTH = 0.31   # [m] 실측 (11/19)


INNER_RADIUS = 1.5  # [m] 안쪽 덕트 반원 반지름. 공지 그림 비율로 어림 (≈ 통로 폭 1.5배), 실측 전 가정값


def default_track(width, block=0.4):
    """공지(261119_미션및운영일정공지.pdf 5쪽) 트랙 그림을 따른 레이아웃.

    - 반시계. 아래 직선(+x) → 오른쪽 반원 → 위 직선(-x) → 왼쪽 반원
    - 카메라 구간(벽 없음): 아래 직선 가운데부터 둘레 1/4 (오른쪽 반원 중간까지)
    - 상자 3개: 위 직선 오른쪽 바깥 벽, 위 직선 왼쪽 끝 안쪽 벽, 왼쪽 반원 출구 안쪽 벽
    - block = 상자 깊이 / 통로 폭. 상자 옆 남는 틈 = width*(1-block)
    치수(직선 6 m, 안쪽 반지름 1.5 m)는 공지에 없어 그림 비율로 어림한 가정값.
    """
    t = Track(width=width, R=INNER_RADIUS + width / 2)
    top0 = t.L + np.pi * t.R            # 위 직선 시작 (오른쪽 끝)
    left0 = 2 * t.L + np.pi * t.R       # 왼쪽 반원 시작 (위쪽)
    t.boxes = [Box(s=top0 + 1.9, side='outer', block=block),
               Box(s=top0 + 5.6, side='inner', block=block),
               Box(s=left0 + 0.7 * np.pi * t.R, side='inner', block=block)]
    return t


def lidar_start_s(track, lead=0.3):
    """LiDAR 구간 평가 출발점 = 카메라 구간(벽 없음) 끝 + lead."""
    return track.break_range[1] + lead


# ─────────────────────── 실측 통로 + 합성 연결 트랙 (12/3) ───────────────────────

class PolyTrack:
    """중심선 폴리라인(닫힌 곡선) + 점마다 좌/우 벽 거리로 정의한 트랙. Track 과 같은 인터페이스
    (perimeter, break_range, to_track, to_world, bounds, occupancy, width, boxes) 라 평가 스크립트가 그대로 씀.

    off 부호는 Track 과 같음: + = 진행 방향 오른쪽(반시계 트랙의 바깥). 벽 = off ≥ w_right 또는 off ≤ -w_left,
    두께 wall_t (벽 뒤쪽은 주변 fill_window [m] 안 최대 벽 거리까지 채움). walled=False 인 점(카메라 구간)은 벽 없음.
    to_track 은 가장 가까운 중심선 점 기준이라, 중심선 곡률 반지름 > 그 쪽 벽 거리 여야 벽이 제대로 그려짐
    (sim_tools/bag_track_profile.py 가 확인해서 출력).
    marks: 평가에서 최소 여유를 따로 볼 진행 위치 [(이름, s)]. 상자는 벽에 이미 들어 있어서 boxes 는 비움.
    """

    def __init__(self, xy, w_left, w_right, walled, wall_t=0.10, room_margin=1.0, width=1.0, marks=(),
                 fill_window=0.4):
        from scipy.spatial import cKDTree
        self.xy = np.asarray(xy, float)
        seg = np.hypot(*np.diff(np.vstack([self.xy, self.xy[:1]]), axis=0).T)
        self.s = np.r_[0.0, np.cumsum(seg)[:-1]]
        self._P = float(seg.sum())
        t = np.roll(self.xy, -1, axis=0) - np.roll(self.xy, 1, axis=0)
        t /= np.linalg.norm(t, axis=1)[:, None]
        self.t = t
        self.n = np.c_[t[:, 1], -t[:, 0]]                     # 오른쪽
        self.yaw = np.unwrap(np.arctan2(t[:, 1], t[:, 0]))
        self.w_left = np.asarray(w_left, float)
        self.w_right = np.asarray(w_right, float)
        self.walled = np.asarray(walled, bool)
        self.wall_t = wall_t
        self.fill_window = fill_window
        self.room_margin = room_margin
        self.width = width                                     # 카메라 구간 이탈 판정용 (합성 구간 폭)
        self.boxes = []
        self.marks = list(marks)
        self._tree = cKDTree(self.xy)
        cam = np.flatnonzero(~self.walled)
        self._break = (float(self.s[cam[0]]), float(self.s[cam[-1]])) if cam.size else (0.0, 0.0)

    @property
    def perimeter(self):
        return self._P

    @property
    def break_range(self):
        return self._break

    def to_track(self, x, y):
        x = np.asarray(x, float)
        y = np.asarray(y, float)
        p = np.stack(np.broadcast_arrays(x, y), axis=-1)
        _, j = self._tree.query(p)
        d = p - self.xy[j]
        along = np.einsum('...i,...i->...', d, self.t[j])
        off = np.einsum('...i,...i->...', d, self.n[j])
        return np.mod(self.s[j] + along, self._P), off

    def _interp(self, s):
        s = float(np.mod(s, self._P))
        k = int(np.searchsorted(self.s, s, side='right') - 1)
        k2 = (k + 1) % len(self.s)
        ds = (self.s[k2] - self.s[k]) % self._P
        f = (s - self.s[k]) / ds if ds > 0 else 0.0
        return k, k2, f

    def to_world(self, s, off=0.0):
        k, k2, f = self._interp(s)
        p = (1 - f) * self.xy[k] + f * self.xy[k2]
        n = (1 - f) * self.n[k] + f * self.n[k2]
        yaw = self.yaw[k] + f * np.angle(np.exp(1j * (self.yaw[k2] - self.yaw[k])))
        return float(p[0] + off * n[0]), float(p[1] + off * n[1]), float(yaw)

    def widths(self, s):
        """s 에서 (w_left, w_right)."""
        k, k2, f = self._interp(s)
        return ((1 - f) * self.w_left[k] + f * self.w_left[k2],
                (1 - f) * self.w_right[k] + f * self.w_right[k2])

    def bounds(self):
        w = max(self.w_left.max(), self.w_right.max()) + self.wall_t + self.room_margin
        return (self.xy[:, 0].min() - w, self.xy[:, 0].max() + w,
                self.xy[:, 1].min() - w, self.xy[:, 1].max() + w)

    def occupancy(self, res):
        x0, x1, y0, y1 = self.bounds()
        w = int(np.ceil((x1 - x0) / res))
        h = int(np.ceil((y1 - y0) / res))
        xs = x0 + (np.arange(w) + 0.5) * res
        ys = y0 + (np.arange(h)[::-1] + 0.5) * res
        X, Y = np.meshgrid(xs, ys)
        _, j = self._tree.query(np.c_[X.ravel(), Y.ravel()])
        j = j.reshape(X.shape)
        off = (X - self.xy[j, 0]) * self.n[j, 0] + (Y - self.xy[j, 1]) * self.n[j, 1]
        from scipy.ndimage import maximum_filter1d
        ds = self._P / len(self.s)
        k = max(1, int(round(self.fill_window / ds)) | 1)
        # 벽 뒤쪽 = 주변 ±fill_window/2 최대 거리 + 두께 → 상자 옆면·파인 곳 계단에 구멍이 안 생김
        wr_back = maximum_filter1d(self.w_right, k, mode='wrap')[j]
        wl_back = maximum_filter1d(self.w_left, k, mode='wrap')[j]
        wr, wl = self.w_right[j], self.w_left[j]
        t = self.wall_t
        wall = ((off >= wr) & (off <= wr_back + t)) | ((off <= -wl) & (off >= -wl_back - t))
        wall &= self.walled[j]
        room = ((X <= x0 + t) | (X >= x1 - t) | (Y <= y0 + t) | (Y >= y1 - t))
        return wall | room, x0, y0

    def save_geometry(self, path):
        np.savetxt(path, np.c_[self.s, self.xy, self.w_left, self.w_right, self.walled],
                   delimiter=',', header='s,x,y,w_left,w_right,walled', comments='',
                   fmt=['%.4f', '%.4f', '%.4f', '%.4f', '%.4f', '%d'])

    @classmethod
    def load_geometry(cls, path, **kw):
        d = np.loadtxt(path, delimiter=',', skiprows=1)
        return cls(d[:, 1:3], d[:, 3], d[:, 4], d[:, 5] > 0.5, **kw)


def _bezier(p0, p1, p2, p3, n=400):
    u = np.linspace(0, 1, n)[:, None]
    return (1 - u) ** 3 * p0 + 3 * (1 - u) ** 2 * u * p1 + 3 * (1 - u) * u ** 2 * p2 + u ** 3 * p3


def measured_track(profile_csv, close_width=1.0, lead_out=1.0, lead_in=1.0, handle=3.5, ds=0.02,
                   blend=0.5, marks=()):
    """실측 통로 프로파일(bag_track_profile.py csv: s,x,y,w_left,w_right) + 합성 연결 → 닫힌 PolyTrack.

    실측 끝(출구) → 직선 lead_out (벽 있음, 폭 close_width) → 3차 베지어 U턴(벽 없음 = 카메라 구간)
    → 직선 lead_in (벽 있음) → 실측 시작. 합성 구간 벽 거리는 실측 끝값에서 blend [m] 동안 close_width/2 로 바뀜.
    실측 구간이 LiDAR 구간 전체, 합성 U턴이 카메라 구간 (실제 트랙의 카메라 구간 모양은 반영 안 함).
    """
    d = np.loadtxt(profile_csv, delimiter=',', skiprows=2, ndmin=2)
    m_xy, m_wl, m_wr = d[:, 1:3], d[:, 3], d[:, 4]
    E, S = m_xy[-1], m_xy[0]
    hE = m_xy[-1] - m_xy[-11]
    hS = m_xy[10] - m_xy[0]
    hE, hS = hE / np.linalg.norm(hE), hS / np.linalg.norm(hS)
    E1 = E + lead_out * hE
    S0 = S - lead_in * hS
    curve = _bezier(E1, E1 + handle * hE, S0 - handle * hS, S0)
    synth = np.vstack([E + np.outer(np.linspace(0, lead_out, 50)[1:], hE), curve[1:],
                       S0 + np.outer(np.linspace(0, lead_in, 50)[1:-1], hS)])
    L = np.r_[0, np.cumsum(np.hypot(*np.diff(np.vstack([E, synth]), axis=0).T))]
    q = np.arange(ds, L[-1] - ds / 2, ds)
    syn = np.c_[np.interp(q, L, np.r_[E[0], synth[:, 0]]), np.interp(q, L, np.r_[E[1], synth[:, 1]])]
    hw = close_width / 2
    fe = np.clip(q / blend, 0, 1)                         # 실측 끝 → 합성
    fs = np.clip((L[-1] - q) / blend, 0, 1)               # 합성 → 실측 시작
    f = np.minimum(fe, fs)
    wl0 = np.where(q < L[-1] / 2, m_wl[-1], m_wl[0])
    wr0 = np.where(q < L[-1] / 2, m_wr[-1], m_wr[0])
    s_wl = (1 - f) * wl0 + f * hw
    s_wr = (1 - f) * wr0 + f * hw
    s_walled = (q <= lead_out) | (q >= L[-1] - lead_in)
    xy = np.vstack([m_xy, syn])
    return PolyTrack(xy, np.r_[m_wl, s_wl], np.r_[m_wr, s_wr],
                     np.r_[np.ones(len(m_xy), bool), s_walled], width=close_width, marks=marks)
