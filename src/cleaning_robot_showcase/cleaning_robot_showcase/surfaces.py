"""Finds flat surfaces (tables, counters, stools ...) in depth-camera points (pure numpy/scipy).

Points (map frame) are binned into a 2D grid; every cell keeps a histogram of its point heights
(1 cm bins). A cell is part of a flat surface when most of its points lie at (nearly) one height
between min_height and max_height; walls and the sides of furniture are rejected because their
points spread over many heights, while a few stray points (the arm passing over, depth noise) are not
enough to spoil a cell. Neighbouring flat cells of
the same height are grouped, and each group becomes a rectangle (centre, size, yaw, height).

Chairs and sofas are skipped: a surface with something 0.25-0.9 m taller standing along most of
one of its long sides (a backrest) is treated as a seat.
"""
import math

import numpy as np
from scipy import ndimage


class SurfaceGrid:
    """Height histogram per 5 cm cell (1 cm bins), stored only for cells that received points.

    The old grid kept the lowest and highest height ever seen in a cell, so one stray point (the arm
    passing over a table, a depth error at an edge, a small map offset) made the cell non-flat for
    good and tables shrank or vanished the longer the robot watched. With a histogram a cell is flat
    when most of its points share one height; occasional strays barely count."""

    def __init__(self, resolution=0.05, size=40.0, origin=(-20.0, -20.0), z_lo=0.2, z_hi=1.6, bin_size=0.01):
        self.res = resolution
        self.n = int(round(size / resolution))
        self.origin = np.array(origin, float)
        self.z_lo, self.z_hi, self.bin = z_lo, z_hi, bin_size
        self.nb = int(round((z_hi - z_lo) / bin_size))
        self.row = np.full(self.n * self.n, -1, np.int64)   # cell -> histogram row
        self.hist = np.zeros((4096, self.nb), np.uint32)
        self.cells_used = np.zeros(4096, np.int64)          # histogram row -> cell
        self.used = 0
        self._stats = None

    def cells(self, xy):
        ij = np.floor((xy - self.origin) / self.res).astype(int)
        return ij[:, 1], ij[:, 0]                          # row (y), col (x)

    def add(self, pts, z_lo=None, z_hi=None):
        """pts: (N, 3) in the map frame."""
        z_lo = self.z_lo if z_lo is None else max(z_lo, self.z_lo)
        z_hi = self.z_hi if z_hi is None else min(z_hi, self.z_hi)
        pts = pts[(pts[:, 2] > z_lo) & (pts[:, 2] < z_hi)]
        if len(pts) == 0:
            return
        r, c = self.cells(pts[:, :2])
        ok = (r >= 0) & (r < self.n) & (c >= 0) & (c < self.n)
        flat = r[ok] * self.n + c[ok]
        b = np.clip(((pts[ok, 2] - self.z_lo) / self.bin).astype(int), 0, self.nb - 1)
        new = np.unique(flat[self.row[flat] < 0])
        if len(new):
            need = self.used + len(new)
            if need > len(self.hist):
                grow = max(need, 2 * len(self.hist))
                self.hist = np.vstack([self.hist, np.zeros((grow - len(self.hist), self.nb), np.uint32)])
                self.cells_used = np.concatenate([self.cells_used, np.zeros(grow - len(self.cells_used), np.int64)])
            self.row[new] = np.arange(self.used, need)
            self.cells_used[self.used:need] = new
            self.used = need
        np.add.at(self.hist, (self.row[flat], b), 1)
        self._stats = None

    def stats(self, band=2, flat_frac=0.8, top_frac=0.05, cap_frac=0.25):
        """Per cell: count, flat-top height (NaN if not flat), robust top (highest 1 cm bin holding
        at least max(3, top_frac) of the cell's points; -inf if none) and cap (highest 3 cm band
        holding at least cap_frac of the points: a horizontal top seen from above, which a backrest
        has and the vertical face of a wall has not; -inf if none)."""
        if self._stats is not None:
            return self._stats
        count = np.zeros(self.n * self.n, np.int64)
        flat_h = np.full(self.n * self.n, np.nan)
        top = np.full(self.n * self.n, -np.inf)
        cap = np.full(self.n * self.n, -np.inf)
        top_any = np.full(self.n * self.n, -np.inf)
        if self.used:
            H = self.hist[:self.used].astype(np.int64)
            cnt = H.sum(1)
            centres = self.z_lo + (np.arange(self.nb) + 0.5) * self.bin
            # points within +-band bins of every bin (sliding window), then the best window
            cs = np.concatenate([np.zeros((len(H), 1), np.int64), np.cumsum(H, 1)], 1)
            lo = np.clip(np.arange(self.nb) - band, 0, self.nb)
            hi = np.clip(np.arange(self.nb) + band + 1, 0, self.nb)
            win = cs[:, hi] - cs[:, lo]
            m = win.argmax(1)
            share = win[np.arange(len(H)), m] / np.maximum(cnt, 1)
            idx = np.arange(self.nb)
            sel = (idx[None, :] >= lo[m][:, None]) & (idx[None, :] < hi[m][:, None])
            wsum = (H * sel).sum(1)
            h = (H * sel * centres[None, :]).sum(1) / np.maximum(wsum, 1)
            def highest(mask):
                last = self.nb - 1 - np.argmax(mask[:, ::-1], 1)
                return np.where(mask.any(1), centres[last], -np.inf)
            thr = np.maximum(3, np.ceil(top_frac * cnt))
            lo1, hi1 = np.clip(np.arange(self.nb) - 1, 0, self.nb), np.clip(np.arange(self.nb) + 2, 0, self.nb)
            win1 = cs[:, hi1] - cs[:, lo1]
            cells = self.cells_used[:self.used]
            count[cells] = cnt
            flat_h[cells] = np.where(share >= flat_frac, h, np.nan)
            top[cells] = highest(H >= thr[:, None])
            top_any[cells] = highest(H >= np.maximum(1, np.ceil(top_frac * cnt))[:, None])
            # sparse cells (1-2 points) can't show a band: take their highest point as before
            need = np.where(cnt < 3, 1, np.maximum(2, cap_frac * cnt))
            cap[cells] = highest(win1 >= need[:, None])
        shape = (self.n, self.n)
        self._stats = (count.reshape(shape), flat_h.reshape(shape), top.reshape(shape), cap.reshape(shape),
                       top_any.reshape(shape))
        return self._stats

    @property
    def count(self):
        return self.stats()[0]

    @property
    def zmax(self):
        """Robust top of each cell (stray points above it are ignored)."""
        return self.stats()[2]

    @property
    def ztop_any(self):
        """Highest height in each cell with any real support (few-point cells: their highest point)."""
        return self.stats()[4]

    @property
    def zcap(self):
        """Height of a horizontal top in each cell (-inf where there is only a vertical face)."""
        return self.stats()[3]

    def points_above(self, r, c, z):
        """How many of cell (r, c)'s points lie above height z."""
        i = self.row[r * self.n + c]
        if i < 0:
            return 0
        b = int(np.clip(np.ceil((z - self.z_lo) / self.bin), 0, self.nb))
        return int(self.hist[i, b:].sum())

    def centre(self, r, c):
        return self.origin[0] + (c + 0.5) * self.res, self.origin[1] + (r + 0.5) * self.res


def min_area_rect(xy):
    """Smallest rotated rectangle around points: (cx, cy, length, width, yaw), length >= width."""
    best = None
    for a in np.radians(np.arange(0.0, 90.0, 1.0)):
        ca, sa = math.cos(a), math.sin(a)
        u = xy[:, 0] * ca + xy[:, 1] * sa
        v = -xy[:, 0] * sa + xy[:, 1] * ca
        du, dv = u.max() - u.min(), v.max() - v.min()
        if best is None or du * dv < best[0]:
            cu, cv = (u.max() + u.min()) / 2, (v.max() + v.min()) / 2
            best = (du * dv, cu * ca - cv * sa, cu * sa + cv * ca, du, dv, a)
    _, cx, cy, du, dv, a = best
    if dv > du:
        du, dv, a = dv, du, a + math.pi / 2
    a = math.atan2(math.sin(a), math.cos(a))
    if a > math.pi / 2:
        a -= math.pi
    elif a < -math.pi / 2:
        a += math.pi
    return cx, cy, du, dv, a


def rect_corners(s):
    ca, sa = math.cos(s["yaw"]), math.sin(s["yaw"])
    hl, hw = s["size"][0] / 2, s["size"][1] / 2
    return [(s["center"][0] + ca * u - sa * v, s["center"][1] + sa * u + ca * v)
            for u, v in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]


def _join_pieces(labels, n, mean, count, join_cells=4, dz=0.03):
    if n < 2:
        return labels, n
    heights = ndimage.median(np.nan_to_num(mean), labels, range(1, n + 1))
    parent = list(range(n + 1))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    objs = ndimage.find_objects(labels)
    for i in range(1, n + 1):
        sl = objs[i - 1]
        if sl is None:
            continue
        pad = join_cells + 1
        r0, r1 = max(0, sl[0].start - pad), min(labels.shape[0], sl[0].stop + pad)
        c0, c1 = max(0, sl[1].start - pad), min(labels.shape[1], sl[1].stop + pad)
        sub = labels[r0:r1, c0:c1]
        grown = ndimage.binary_dilation(sub == i, structure=np.ones((3, 3)), iterations=join_cells)
        # the gap between pieces must be seen floor/table, not a wall: only join across cells whose
        # top is near this height or that hold no points
        gap = grown & (sub == 0)
        top = mean[r0:r1, c0:c1]
        blocked = gap & (count[r0:r1, c0:c1] > 0) & (np.abs(np.nan_to_num(top) - heights[i - 1]) > 0.15) \
            & (np.nan_to_num(top) > heights[i - 1])
        if blocked.sum() > 0.5 * max(1, gap.sum()):
            continue
        for j in np.unique(sub[grown]):
            if j > 0 and j != i and abs(heights[j - 1] - heights[i - 1]) < dz:
                parent[root(j)] = root(i)
    roots = {}
    lut = np.zeros(n + 1, np.int32)
    for i in range(1, n + 1):
        lut[i] = roots.setdefault(root(i), len(roots) + 1)
    return lut[labels], len(roots)


def find_surfaces(g, min_height=0.38, max_height=1.12, flat_tol=0.025, min_points=3, min_width=0.28,
                  min_area=0.12, back_rise=(0.25, 0.9), min_fill=0.55):
    count, mean = g.stats(band=max(1, int(round(flat_tol / g.bin))))[:2]
    flat = (count >= min_points) & np.isfinite(mean) & (mean >= min_height) & (mean <= max_height)
    labels, n = ndimage.label(flat, structure=np.ones((3, 3)))
    # One top can come out as several pieces (cells seen at a grazing angle or with depth noise in
    # between fail the flatness test). Join pieces of the same height that nearly touch.
    labels, n = _join_pieces(labels, n, mean, g.count, join_cells=4, dz=0.03)
    out = []
    for k in range(1, n + 1):
        rr, cc = np.nonzero(labels == k)
        if len(rr) * g.res ** 2 < min_area:
            continue
        zs = mean[rr, cc]
        h = float(np.median(zs))
        keep = np.abs(zs - h) < 0.03                    # one height per surface (drops stray cells)
        rr, cc = rr[keep], cc[keep]
        if len(rr) * g.res ** 2 < min_area:
            continue
        # the outer ring of a top also holds points of its edge face (not flat), but its highest
        # point is still the top: grow into neighbouring cells whose top matches
        mask = np.zeros_like(flat)
        mask[rr, cc] = True
        for _ in range(2):
            ring = ndimage.binary_dilation(mask, structure=np.ones((3, 3))) & ~mask & (g.count > 0) \
                & (np.abs(g.ztop_any - h) < 0.015)
            if not ring.any():
                break
            mask |= ring
        rr, cc = np.nonzero(mask)
        x, y = g.centre(rr, cc)
        xy = np.stack([x, y], 1)
        # cell corners, so the rectangle covers whole cells
        corners = np.concatenate([xy + np.array(d) * g.res / 2 for d in ((1, 1), (1, -1), (-1, 1), (-1, -1))])
        cx, cy, length, width, yaw = min_area_rect(corners)
        if width < min_width:
            continue
        # a real top fills its rectangle; a mostly empty one is pieces of different things (or one
        # thing seen twice in a shifted map) joined together
        if ndimage.binary_fill_holes(mask).sum() * g.res ** 2 < min_fill * length * width:
            continue
        s = {"center": [round(float(cx), 3), round(float(cy), 3)], "size": [round(float(length), 3), round(float(width), 3)],
             "yaw": round(float(yaw), 4), "height": round(h, 3), "area": round(len(rr) * g.res ** 2, 3)}
        s["seat"] = _has_backrest(g, s, h, back_rise)
        s["objects"] = _objects_on(g, s, h)
        out.append(s)
    return out


def _objects_on(g, s, h, margin=0.08):
    """Cells on (or overhanging) the surface with something standing on it: [[x, y, top], ...]."""
    ca, sa = math.cos(s["yaw"]), math.sin(s["yaw"])
    hl, hw = s["size"][0] / 2 + margin, s["size"][1] / 2 + margin
    objs = []
    for u in np.arange(-hl, hl + 1e-6, g.res):
        for v in np.arange(-hw, hw + 1e-6, g.res):
            x, y = s["center"][0] + ca * u - sa * v, s["center"][1] + sa * u + ca * v
            r, c = g.cells(np.array([[x, y]]))
            r, c = int(r[0]), int(c[0])
            # something standing on the top (a TV, a lamp): at least 3 points above it. Counting points
            # rather than a height band also catches thin vertical things whose points spread out.
            if 0 <= r < g.n and 0 <= c < g.n and g.points_above(r, c, h + 0.05) >= 3 \
                    and abs(u) <= hl - margin - g.res / 2 and abs(v) <= hw - margin - g.res / 2:
                objs.append([round(float(x), 3), round(float(y), 3), round(float(max(g.ztop_any[r, c], h + 0.05)), 3)])
    return objs


def _has_backrest(g, s, h, rise):
    """True if something rise[0]..rise[1] taller runs along >= 60% of one long side (both pairs of
    sides for a near-square seat)."""
    ca, sa = math.cos(s["yaw"]), math.sin(s["yaw"])
    hl, hw = s["size"][0] / 2, s["size"][1] / 2
    sides = [(1, False), (-1, False)]                  # long sides (+v / -v)
    if hw >= 0.8 * hl:
        sides += [(1, True), (-1, True)]               # short sides too (+u / -u)
    for sign, along_v in sides:
        half_len, half_off = (hw, hl) if along_v else (hl, hw)
        hits = tot = 0
        for t in np.arange(-half_len + 0.05, half_len - 0.05, g.res):
            found = False
            for off in (0.04, 0.09, 0.14):
                u, v = (sign * (half_off + off), t) if along_v else (t, sign * (half_off + off))
                x, y = s["center"][0] + ca * u - sa * v, s["center"][1] + sa * u + ca * v
                r, c = g.cells(np.array([[x, y]]))
                r, c = int(r[0]), int(c[0])
                if 0 <= r < g.n and 0 <= c < g.n and g.count[r, c] > 0 and h + rise[0] <= g.zcap[r, c] <= h + rise[1]:
                    found = True
                    break
            hits += found
            tot += 1
        if tot and hits / tot >= 0.6:
            return True
    return False


def near_segments(p, segs, radius):
    """Mask of points (N, 3) closer than radius to any segment (a, b) - used to drop the robot's own
    arm from the camera points."""
    hit = np.zeros(len(p), bool)
    for a, b in segs:
        a, b = np.asarray(a, float), np.asarray(b, float)
        ab = b - a
        L2 = float(ab @ ab)
        t = np.zeros(len(p)) if L2 < 1e-9 else np.clip((p - a) @ ab / L2, 0.0, 1.0)
        d = np.linalg.norm(p - (a + t[:, None] * ab), axis=1)
        hit |= d < radius
    return hit
