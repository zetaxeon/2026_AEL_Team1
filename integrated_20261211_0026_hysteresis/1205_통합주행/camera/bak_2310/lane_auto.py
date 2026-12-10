
"""Automatic yellow-tape lane labels for the camera track.

Coordinates: rear-axle ground frame, x forward, y left, metres (same as the existing pipeline).
Image input: raw (distorted) BGR at any size; it is resized to 640x400, undistorted with the
recorded K/D, and projected with the measured-floor H_i2g for undistorted 640x400 pixels.

Targets follow pure pursuit: for each lookahead radius r, the point where the track centreline
crosses the circle of radius r around the rear axle. No y=f(x) fit and no near-field extrapolation.
"""
import numpy as np, cv2, yaml

WORK = (640, 400)
GRID = dict(x0=0.40, x1=3.00, y0=-1.60, y1=1.60, res=0.01)
HSV_LO, HSV_HI = (18, 50, 120), (36, 255, 255)   # unchanged from camsim/real.py
HALF_WIDTH = 0.55                                  # user-confirmed inner gap 1.10 m
RADII = (1.25, 1.5, 2.0)
MAX_PIECE_THICK_M = 0.21   # tape pieces measured up to 0.18 m thick on the floor grid; sunlit floor patches 0.23-0.48 m
MIN_PIECE_MEDIAN_S = 56    # sunlit beige floor pieces had median saturation 48-55; dropping pieces below 56 kept every
                           # 1.25/1.5 m target on the 39 human-reviewed frames (tuned on 8 frames of run 17:00, 37-40 s)

def grid_matrix(g=GRID):
    r = g['res']
    return np.array([[0, -1/r, g['y1']/r], [-1/r, 0, g['x1']/r], [0, 0, 1.]])

def grid_shape(g=GRID):
    return int(round((g['x1']-g['x0'])/g['res'])), int(round((g['y1']-g['y0'])/g['res']))  # rows, cols

def to_grid(p, g=GRID):
    p = np.asarray(p, float).reshape(-1, 2)
    return np.column_stack([(g['x1']-p[:, 0])/g['res'], (g['y1']-p[:, 1])/g['res']])   # row, col

def to_ground(rows, cols, g=GRID):
    return np.column_stack([g['x1']-np.asarray(rows)*g['res'], g['y1']-np.asarray(cols)*g['res']])

def project(H, pts):
    pts = np.asarray(pts, float).reshape(-1, 2)
    h = np.c_[pts, np.ones(len(pts))] @ H.T
    return h[:, :2]/h[:, 2:3]

class LaneLabeler:
    def __init__(self, ost_yaml, H_i2g_640):
        c = yaml.safe_load(open(ost_yaml))
        K = np.array(c['camera_matrix']['data'], float).reshape(3, 3)
        self.D = np.array(c['distortion_coefficients']['data'], float)
        size = (int(c['image_width']), int(c['image_height']))
        self.K = np.diag([WORK[0]/size[0], WORK[1]/size[1], 1.]) @ K
        self.maps = cv2.initUndistortRectifyMap(self.K, self.D, None, self.K, WORK, cv2.CV_32FC1)
        self.H = np.asarray(H_i2g_640, float)
        self.M = grid_matrix() @ self.H
        rows, cols = grid_shape()
        valid = cv2.remap(np.full(WORK[::-1], 255, np.uint8), *self.maps, cv2.INTER_NEAREST)
        self.fov = cv2.warpPerspective(cv2.erode(valid, np.ones((5, 5), np.uint8)), self.M, (cols, rows),
                                       flags=cv2.INTER_NEAREST) > 0

    def undistort(self, bgr):
        if bgr.shape[1::-1] != WORK:
            bgr = cv2.resize(bgr, WORK, interpolation=cv2.INTER_AREA)
        return cv2.remap(bgr, *self.maps, cv2.INTER_LINEAR)

    def image_mask(self, und):
        m = cv2.inRange(cv2.cvtColor(und, cv2.COLOR_BGR2HSV), HSV_LO, HSV_HI)
        return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))

    def ground_mask(self, img_mask):
        rows, cols = grid_shape()
        g = cv2.warpPerspective(img_mask, self.M, (cols, rows), flags=cv2.INTER_NEAREST)
        g = cv2.morphologyEx(g, cv2.MORPH_CLOSE, np.ones((7, 3), np.uint8))   # far rows are sparse along x
        g[~self.fov] = 0
        return g

    def split_sides(self, gmask, min_area=40, link_m=0.30, margin_m=0.30, seed_min_abs_y=0.15):
        """Assign tape pieces to left/right by continuity.

        Pieces are visited nearest-first. A piece that comes within link_m of an already assigned
        side (and is at least margin_m farther from the other side) joins that side, so an outer tape
        that bends across the front stays one side. A piece with no such link is seeded by the sign of
        y at its point nearest the rear axle, but only if |y| >= seed_min_abs_y; otherwise it is left
        unassigned (reported, not used).
        """
        n, lab, st, _ = cv2.connectedComponentsWithStats(gmask)
        pieces = []
        for k in range(1, n):
            if st[k, cv2.CC_STAT_AREA] < min_area: continue
            rr, cc = np.nonzero(lab == k); P = to_ground(rr, cc)
            i = int(np.argmin(np.hypot(P[:, 0], P[:, 1])))
            pieces.append(dict(k=k, near=P[i], dist=float(np.hypot(*P[i])), rr=rr, cc=cc))
        pieces.sort(key=lambda p: p['dist'])
        L = np.zeros_like(gmask); R = np.zeros_like(gmask); todo = list(pieces); unassigned = []
        changed = True
        while todo and changed:
            changed = False
            fL, fR = distance_field(L), distance_field(R)
            for p in list(todo):
                dl = float(fL[p['rr'], p['cc']].min()) if fL is not None else np.inf
                dr = float(fR[p['rr'], p['cc']].min()) if fR is not None else np.inf
                side = None
                if dl < link_m and dr > dl + margin_m: side = L
                elif dr < link_m and dl > dr + margin_m: side = R
                if side is not None:
                    side[p['rr'], p['cc']] = 255; todo.remove(p); changed = True; break
            if not changed and todo:
                for p in todo:      # seed: nearest unlinked piece with a clear side
                    if abs(p['near'][1]) >= seed_min_abs_y:
                        (L if p['near'][1] > 0 else R)[p['rr'], p['cc']] = 255
                        todo.remove(p); changed = True; break
        unassigned = [p['near'].tolist() for p in todo]
        return L, R, unassigned

    def filter_pieces(self, gmask, und, img_mask):
        """Drop pieces that are not tape-like: too thick (floor patches) or too pale (low median saturation)."""
        rows, cols = grid_shape()
        S = cv2.warpPerspective(cv2.cvtColor(und, cv2.COLOR_BGR2HSV)[:, :, 1], self.M, (cols, rows), flags=cv2.INTER_NEAREST)
        mg = cv2.warpPerspective(img_mask, self.M, (cols, rows), flags=cv2.INTER_NEAREST) > 0
        n, lab, st, _ = cv2.connectedComponentsWithStats(gmask); dropped = []
        # pieces never touch, so one transform of the whole mask equals the per-piece transforms
        dt = cv2.distanceTransform(gmask, cv2.DIST_L2, 5) * GRID['res']
        for k in range(1, n):
            comp = lab == k
            thick = 2 * float(np.percentile(dt[comp], 99))
            s = S[comp & mg]; s_med = float(np.median(s)) if len(s) else 0.0
            if thick > MAX_PIECE_THICK_M or s_med < MIN_PIECE_MEDIAN_S:
                gmask[comp] = 0; dropped.append(dict(thick=round(thick, 3), s_med=s_med, area_m2=round(int(st[k, cv2.CC_STAT_AREA]) * GRID['res']**2, 4)))
        return gmask, dropped

    def label_image(self, bgr):
        und = self.undistort(bgr)
        m = self.image_mask(und)
        gm, dropped = self.filter_pieces(self.ground_mask(m), und, m)
        L, R, amb = self.split_sides(gm)
        out = targets_from_sides(L, R, self.fov)
        out['ambiguous_pieces'] = amb
        out['dropped_pieces'] = dropped
        out['masks'] = (L, R)
        return out

def distance_field(side_mask):
    if not side_mask.any(): return None
    return cv2.distanceTransform(255 - side_mask, cv2.DIST_L2, 5) * GRID['res']

def sample(field, pts):
    rc = np.rint(to_grid(pts)).astype(int)
    rows, cols = grid_shape()
    ok = (rc[:, 0] >= 0) & (rc[:, 0] < rows) & (rc[:, 1] >= 0) & (rc[:, 1] < cols)
    v = np.full(len(pts), np.nan)
    v[ok] = field[rc[ok, 0], rc[ok, 1]]
    return v

def _root(th, f, i0, i1, target=0.0):
    """First crossing of f=target walking from index i0 to i1; linear interpolation in theta."""
    step = 1 if i1 >= i0 else -1
    idx = np.arange(i0, i1 + step, step)
    if len(idx) < 2: return None
    fa, fb = f[idx[:-1]], f[idx[1:]]
    with np.errstate(invalid='ignore'):
        ok = np.isfinite(fa) & np.isfinite(fb) & ((fa - target) * (fb - target) <= 0) & (fa != fb)
    k = np.flatnonzero(ok)
    if not len(k): return None
    a, b = idx[k[0]], idx[k[0] + 1]
    t = (target - f[a]) / (f[b] - f[a])
    return th[a] + t * (th[b] - th[a])

def targets_from_sides(L, R, fov, radii=RADII, hit_m=0.012):
    dL, dR = distance_field(L), distance_field(R)
    th = np.radians(np.arange(-85, 85.001, 0.1))
    res = {}
    for r in radii:
        P = np.c_[r*np.cos(th), r*np.sin(th)]
        fv = sample(fov.astype(np.float32), P) > 0
        fl = sample(dL, P) if dL is not None else np.full(len(th), np.nan)
        fr = sample(dR, P) if dR is not None else np.full(len(th), np.nan)
        hl = np.flatnonzero(fl <= hit_m); hr = np.flatnonzero(fr <= hit_m)
        rec = dict(r=r, method='none')
        # interior arc: a right-tape hit followed (counter-clockwise) by the next left-tape hit
        if len(hl) and len(hr):
            # for each right hit i: first left hit j above it, kept only if no right hit lies between
            jpos = np.searchsorted(hl, hr, side='right')
            has = jpos < len(hl)
            i_c, j_c = hr[has], hl[jpos[has]]
            nxt = np.r_[hr[1:], np.iinfo(np.int64).max][has]      # next right hit after i (hr is sorted)
            keep = nxt >= j_c
            pairs = list(zip(i_c[keep].tolist(), j_c[keep].tolist()))
            if pairs:
                i, j = min(pairs, key=lambda p: abs(th[(p[0]+p[1])//2]))
                tc = _root(th, fl - fr, i, j)
                tl = _root(th, fl, j, i, HALF_WIDTH); tr = _root(th, fr, i, j, HALF_WIDTH)
                if tc is not None:
                    k = int(np.argmin(abs(th - tc)))
                    rec.update(method='both', theta=float(tc), width=float(fl[k] + fr[k]),
                               from_left=None if tl is None else float(r*(tl - tc)),
                               from_right=None if tr is None else float(r*(tr - tc)))
        if rec['method'] == 'none' and len(hl):
            j = hl.min(); t = _root(th, fl, j, 0, HALF_WIDTH)
            if t is not None: rec.update(method='left_only', theta=float(t))
        if rec['method'] == 'none' and len(hr):
            i = hr.max(); t = _root(th, fr, i, len(th)-1, HALF_WIDTH)
            if t is not None: rec.update(method='right_only', theta=float(t))
        if 'theta' in rec:
            rec['x'], rec['y'] = float(r*np.cos(rec['theta'])), float(r*np.sin(rec['theta']))
            rec['in_fov'] = bool(sample(fov.astype(np.float32), [[rec['x'], rec['y']]])[0] > 0)
        res[r] = rec
    return res

def polyline_mask(polys_ground):
    rows, cols = grid_shape(); m = np.zeros((rows, cols), np.uint8)
    for p in polys_ground:
        if len(p) < 2: continue
        rc = to_grid(p)[:, ::-1]                      # (col,row) for cv2
        cv2.polylines(m, [np.rint(rc*16).astype(np.int32)], False, 255, 1, cv2.LINE_8, shift=4)
    return m
