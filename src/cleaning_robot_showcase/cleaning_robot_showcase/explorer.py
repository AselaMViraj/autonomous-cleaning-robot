"""Frontier exploration on a growing SLAM map (pure numpy/scipy, no ROS).

A frontier is free space next to unknown space. Frontier cells are grouped into clusters; for each
cluster the goal is the nearest spot the robot can actually stand on (free space shrunk by the
robot's half-width, connected to where the robot is). The next goal is the cluster with the best
size-vs-travel-distance score. Exploration ends when no reachable frontier is left.
"""
import math
from collections import deque

import numpy as np
from scipy import ndimage

from .coverage import disk

FREE_MAX = 25        # occupancy values 0..FREE_MAX count as free


def frontier_clusters(grid, min_cells=6):
    free = (grid >= 0) & (grid <= FREE_MAX)
    unknown = grid < 0
    near_unknown = ndimage.binary_dilation(unknown, structure=np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]]))
    front = free & near_unknown
    labels, n = ndimage.label(front, structure=np.ones((3, 3)))
    out = []
    for k in range(1, n + 1):
        rr, cc = np.nonzero(labels == k)
        if len(rr) >= min_cells:
            out.append((rr, cc))
    return out


def standable(grid, res, half_width):
    """Cells where the robot centre can stand: known free, at least half_width from obstacles and
    unknown space (unknown counts as an obstacle until seen)."""
    free = (grid >= 0) & (grid <= FREE_MAX)
    return ndimage.binary_erosion(free, structure=disk(half_width / res))


def bfs_distance(mask, start_rc):
    """Grid distance (cells, 8-connected) from start over mask; inf where unreachable."""
    dist = np.full(mask.shape, np.inf)
    r0, c0 = start_rc
    if not (0 <= r0 < mask.shape[0] and 0 <= c0 < mask.shape[1]):
        return dist
    if not mask[r0, c0]:                       # robot slightly inside the margin: start from the nearest cell
        rr, cc = np.nonzero(mask)
        if len(rr) == 0:
            return dist
        k = np.argmin((rr - r0) ** 2 + (cc - c0) ** 2)
        if (rr[k] - r0) ** 2 + (cc[k] - c0) ** 2 > 16 ** 2:
            return dist
        r0, c0 = rr[k], cc[k]
    dist[r0, c0] = 0
    q = deque([(r0, c0)])
    steps = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1), (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    H, W = mask.shape
    while q:
        r, c = q.popleft()
        d = dist[r, c]
        for dr, dc, w in steps:
            nr, nc = r + dr, c + dc
            if 0 <= nr < H and 0 <= nc < W and mask[nr, nc] and dist[nr, nc] > d + w:
                dist[nr, nc] = d + w
                q.append((nr, nc))
    return dist


def with_robot(grid, res, origin, robot_xy, radius=0.45, pad=1.5):
    """The map grown to include the robot, with the robot's own footprint marked free (it is standing
    there, even if the forward-looking lidar hasn't seen that floor yet). Returns (grid, origin)."""
    rx, ry = robot_xy
    x0, y0 = min(origin[0], rx - pad), min(origin[1], ry - pad)
    x1 = max(origin[0] + grid.shape[1] * res, rx + pad)
    y1 = max(origin[1] + grid.shape[0] * res, ry + pad)
    dc, dr = int(round((origin[0] - x0) / res)), int(round((origin[1] - y0) / res))
    out = np.full((int(math.ceil((y1 - y0) / res)) + 1, int(math.ceil((x1 - x0) / res)) + 1), -1, np.int16)
    out[dr:dr + grid.shape[0], dc:dc + grid.shape[1]] = grid
    org = (origin[0] - dc * res, origin[1] - dr * res)
    r, c = int((ry - org[1]) / res), int((rx - org[0]) / res)
    k = int(radius / res)
    yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
    m = yy ** 2 + xx ** 2 <= k * k
    sub = out[r - k:r + k + 1, c - k:c + k + 1]
    sub[m & (sub != 100)] = 0
    return out, org


def next_goal(grid, res, origin, robot_xy, half_width=0.42, min_cells=6, blacklist=(), reach_radius=1.5,
              size_weight=0.4):
    """Best frontier goal (x, y, yaw facing the frontier) or None when exploration is done."""
    grid, origin = with_robot(grid, res, origin, robot_xy)
    stand = standable(grid, res, half_width)
    r0 = int((robot_xy[1] - origin[1]) / res)
    c0 = int((robot_xy[0] - origin[0]) / res)
    dist = bfs_distance(stand, (r0, c0))
    reach = np.isfinite(dist)
    best = None
    k = int(reach_radius / res)
    for rr, cc in frontier_clusters(grid, min_cells):
        cr, cc_ = float(rr.mean()), float(cc.mean())
        cx, cy = origin[0] + (cc_ + 0.5) * res, origin[1] + (cr + 0.5) * res
        if any(math.dist((cx, cy), b) < 0.6 for b in blacklist):
            continue
        # nearest reachable standing cell to the cluster (within reach_radius of one of its cells)
        r_lo, r_hi = max(0, rr.min() - k), min(grid.shape[0], rr.max() + k + 1)
        c_lo, c_hi = max(0, cc.min() - k), min(grid.shape[1], cc.max() + k + 1)
        sub = reach[r_lo:r_hi, c_lo:c_hi]
        if not sub.any():
            continue
        sr, sc = np.nonzero(sub)
        sr, sc = sr + r_lo, sc + c_lo
        d2 = (sr - cr) ** 2 + (sc - cc_) ** 2
        j = int(np.argmin(d2))
        if math.sqrt(d2[j]) * res > reach_radius:
            continue
        gr, gc = sr[j], sc[j]
        travel = dist[gr, gc] * res
        score = travel - size_weight * len(rr) * res
        if best is None or score < best[0]:
            gx, gy = origin[0] + (gc + 0.5) * res, origin[1] + (gr + 0.5) * res
            best = (score, (gx, gy, math.atan2(cy - gy, cx - gx)), (cx, cy))
    if best is None:
        return None
    return best[1], best[2]


def solid_blobs(grid, res, origin, min_depth=0.3, max_span=3.5, outline_r=2.0):
    """Furniture standing against a wall: the lidar sees its front face but never the wall behind it,
    so the map shows a notch in the house outline. Smoothing the outline (closing with a outline_r
    disc) fills notches up to a few metres wide; unknown space inside the smoothed outline is solid.
    Opening the solid with a min_depth disc removes walls (thinner) and keeps furniture (deeper).
    Returns [(cx, cy, span_m)]."""
    pad = int(math.ceil((outline_r + 0.5) / res))        # the map ends just past the walls: pad it
    grid = np.pad(grid, pad, constant_values=-1)
    origin = (origin[0] - pad * res, origin[1] - pad * res)
    occ = grid >= 65
    unknown = grid < 0
    known = ~unknown
    grown = ndimage.distance_transform_edt(~known) * res <= outline_r
    closed = known | (ndimage.distance_transform_edt(grown) * res > outline_r)
    inside = ndimage.binary_fill_holes(closed)
    solid = occ | (unknown & inside)
    thick = ndimage.binary_opening(solid, structure=disk(min_depth / 2 / res))
    labels, _ = ndimage.label(thick, structure=np.ones((3, 3)))
    out = []
    for k, sl in enumerate(ndimage.find_objects(labels), start=1):
        if sl is None:
            continue
        rr, cc = np.nonzero(labels[sl] == k)
        span = max(sl[0].stop - sl[0].start, sl[1].stop - sl[1].start) * res
        if span > max_span or len(rr) * res * res < 0.06:
            continue
        cy = origin[1] + (rr.mean() + sl[0].start + 0.5) * res
        cx = origin[0] + (cc.mean() + sl[1].start + 0.5) * res
        out.append((float(cx), float(cy), float(span)))
    return out


def furniture_candidates(grid, res, origin, max_span=3.2, join=0.25, merge=1.1, with_wall_blobs=True):
    """Compact obstacle groups in the lidar map that could be furniture (table bases, legs, islands).
    Occupied cells closer than `join` are grouped (four legs -> one table). Long groups are walls and
    are skipped. Returns [(cx, cy, span_m)]."""
    occ = grid >= 65
    grown = ndimage.binary_dilation(occ, structure=disk(join / 2 / res))
    labels, n = ndimage.label(grown, structure=np.ones((3, 3)))
    out = []
    for k, sl in enumerate(ndimage.find_objects(labels), start=1):
        if sl is None:
            continue
        h = (sl[0].stop - sl[0].start) * res - join
        w = (sl[1].stop - sl[1].start) * res - join
        span = max(h, w)
        if span > max_span:
            continue
        rr, cc = np.nonzero((labels[sl] == k) & occ[sl])
        if len(rr) == 0:
            continue
        cy = origin[1] + (rr.mean() + sl[0].start + 0.5) * res
        cx = origin[0] + (cc.mean() + sl[1].start + 0.5) * res
        out.append([cx, cy, span, 1])
    if with_wall_blobs:
        out += [[x, y, sp, 1] for x, y, sp in solid_blobs(grid, res, origin)]
    # legs of one table are separate blobs (and a blob can be found both ways): merge close centres
    merged = True
    while merged:
        merged = False
        for i in range(len(out)):
            for j in range(i + 1, len(out)):
                a, b = out[i], out[j]
                if math.dist(a[:2], b[:2]) < merge:
                    n = a[3] + b[3]
                    out[i] = [(a[0] * a[3] + b[0] * b[3]) / n, (a[1] * a[3] + b[1] * b[3]) / n,
                              max(a[2], b[2], math.dist(a[:2], b[:2])), n]
                    del out[j]
                    merged = True
                    break
            if merged:
                break
    return [(float(x), float(y), float(sp)) for x, y, sp, _ in out]


def view_point(grid, res, origin, robot_xy, target, dist_range=(1.1, 1.7), half_width=0.42, avoid=()):
    """Reachable spot dist_range away from target, facing it, nearest to the robot (by travel).
    Returns (x, y, yaw) or None."""
    grid, origin = with_robot(grid, res, origin, robot_xy)
    stand = standable(grid, res, half_width)
    r0 = int((robot_xy[1] - origin[1]) / res)
    c0 = int((robot_xy[0] - origin[0]) / res)
    dist = bfs_distance(stand, (r0, c0))
    yy, xx = np.mgrid[0:grid.shape[0], 0:grid.shape[1]]
    px = origin[0] + (xx + 0.5) * res
    py = origin[1] + (yy + 0.5) * res
    d = np.hypot(px - target[0], py - target[1])
    ok = np.isfinite(dist) & (d >= dist_range[0]) & (d <= dist_range[1])
    for ax, ay in avoid:                                 # another side than the spots already tried
        ok &= np.hypot(px - ax, py - ay) > 0.9
    if not ok.any():
        return None
    cost = np.where(ok, dist * res + 3.0 * np.abs(d - 1.35), np.inf)  # clear of the body filter, still close
    r, c = np.unravel_index(int(np.argmin(cost)), cost.shape)
    gx, gy = float(px[r, c]), float(py[r, c])
    return gx, gy, math.atan2(target[1] - gy, target[0] - gx)
