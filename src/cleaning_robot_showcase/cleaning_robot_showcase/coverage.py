"""Floor-coverage planning on an occupancy grid (pure numpy/scipy, no ROS).

Boustrophedon decomposition: the free space the robot centre can reach is cut into
row segments one lane apart; segments that overlap from row to row are chained into
"cells" (one room, one side of an obstacle ...). Each cell is cleaned in a zig-zag,
and cells are visited nearest-first, so the robot finishes one area before moving on.
"""
import math

import numpy as np
from scipy import ndimage


def disk(radius_cells):
    r = int(math.ceil(radius_cells))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    return (xx ** 2 + yy ** 2) <= radius_cells ** 2


def reachable_centres(grid, resolution, robot_radius, occ_thresh=50, seed_xy=None, origin_xy=(0.0, 0.0)):
    """Cells where the robot centre can stand: free space eroded by the robot radius,
    restricted to the component containing seed_xy (or the largest one)."""
    free = (grid >= 0) & (grid < occ_thresh)
    safe = ndimage.binary_erosion(free, structure=disk(robot_radius / resolution))
    labels, n = ndimage.label(safe)
    if n == 0:
        return safe
    keep = None
    if seed_xy is not None:
        c = int((seed_xy[0] - origin_xy[0]) / resolution)
        r = int((seed_xy[1] - origin_xy[1]) / resolution)
        if 0 <= r < grid.shape[0] and 0 <= c < grid.shape[1] and labels[r, c] > 0:
            keep = labels[r, c]
    if keep is None:
        keep = int(np.argmax(ndimage.sum(safe, labels, range(1, n + 1)))) + 1
    return labels == keep


def cleanable_area(reach, resolution, head_half_width):
    """Floor the cleaning head can sweep = reachable centres grown by the head half-width."""
    return ndimage.binary_dilation(reach, structure=disk(head_half_width / resolution))


def _row_segments(row, min_len):
    edges = np.diff(np.concatenate([[0], row.astype(np.int8), [0]]))
    starts = np.nonzero(edges == 1)[0]
    ends = np.nonzero(edges == -1)[0] - 1
    return [(int(s), int(e)) for s, e in zip(starts, ends) if e - s >= min_len]


def decompose(reach, lane_cells, min_len):
    """Chain row segments (every lane_cells rows) into cells. Returns list of cells,
    each a list of (row, c0, c1) from bottom to top."""
    cells, active = [], []          # active: list of (cell_index, (c0, c1)) from the previous lane
    for r in range(lane_cells // 2, reach.shape[0], lane_cells):
        segs = _row_segments(reach[r], min_len)
        new_active = []
        overlaps = {}
        for s in segs:
            hits = [a for a in active if not (s[1] < a[1][0] or s[0] > a[1][1])]
            overlaps[s] = hits
        used = {}
        for a in active:
            used[a[0]] = sum(1 for s in segs if a in overlaps[s])
        for s in segs:
            hits = overlaps[s]
            if len(hits) == 1 and used[hits[0][0]] == 1:
                idx = hits[0][0]            # simple continuation of one cell
            else:
                idx = len(cells)            # split or merge -> start a new cell
                cells.append([])
            cells[idx].append((r, s[0], s[1]))
            new_active.append((idx, s))
        active = new_active
    return [c for c in cells if c]


def plan_coverage(grid, resolution, origin_xy, start_xy, robot_radius=0.45, lane=0.45, min_segment=0.3,
                  occ_thresh=50, region=None, drive_radius=None):
    """Returns (lanes, reach) where lanes is an ordered list of ((x0, y0), (x1, y1)) in map
    coordinates, alternating direction inside each cell; region = (xmin, ymin, xmax, ymax) to limit.
    drive_radius (smaller than robot_radius): lanes go in every room the robot can drive to with this
    clearance, not only the one it stands in (robot_radius alone closes doorways)."""
    if drive_radius is None:
        reach = reachable_centres(grid, resolution, robot_radius, occ_thresh, start_xy, origin_xy)
    else:
        drivable = reachable_centres(grid, resolution, drive_radius, occ_thresh, start_xy, origin_xy)
        free = (grid >= 0) & (grid < occ_thresh)
        reach = ndimage.binary_erosion(free, structure=disk(robot_radius / resolution)) & drivable
    if region is not None:
        xmin, ymin, xmax, ymax = region
        h, w = reach.shape
        xs = origin_xy[0] + (np.arange(w) + 0.5) * resolution
        ys = origin_xy[1] + (np.arange(h) + 0.5) * resolution
        reach = reach & ((ys[:, None] >= ymin) & (ys[:, None] <= ymax)) & ((xs[None, :] >= xmin) & (xs[None, :] <= xmax))
    lane_cells = max(1, int(round(lane / resolution)))
    cells = decompose(reach, lane_cells, int(min_segment / resolution))

    def xy(r, c):
        return origin_xy[0] + (c + 0.5) * resolution, origin_xy[1] + (r + 0.5) * resolution

    cell_lanes = []
    for cell in cells:
        lanes = []
        for k, (r, c0, c1) in enumerate(cell):
            a, b = xy(r, c0), xy(r, c1)
            lanes.append((a, b) if k % 2 == 0 else (b, a))
        cell_lanes.append(lanes)

    # visit cells nearest-first; enter each cell from whichever end is closer
    ordered, pos = [], start_xy
    remaining = list(range(len(cell_lanes)))
    while remaining:
        def entry_cost(i):
            first = cell_lanes[i][0][0]
            last = cell_lanes[i][-1][1]
            return min(math.dist(pos, first), math.dist(pos, last))
        i = min(remaining, key=entry_cost)
        remaining.remove(i)
        lanes = cell_lanes[i]
        if math.dist(pos, lanes[-1][1]) < math.dist(pos, lanes[0][0]):
            lanes = [(b, a) for a, b in reversed(lanes)]
        ordered.extend(lanes)
        pos = lanes[-1][1]
    return ordered, reach


def lane_poses(lanes):
    """(x, y, yaw) for the start and end of each lane, yaw along the lane."""
    out = []
    for (x0, y0), (x1, y1) in lanes:
        yaw = math.atan2(y1 - y0, x1 - x0)
        out.append((x0, y0, yaw))
        out.append((x1, y1, yaw))
    return out


def paint_footprint(mask, resolution, origin_xy, pose, x_min, x_max, half_width):
    """Mark cells under a rectangular cleaning head (robot frame x_min..x_max, |y| <= half_width)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    step = resolution / 2
    for u in np.arange(x_min, x_max + 1e-9, step):
        for v in np.arange(-half_width, half_width + 1e-9, step):
            pts.append((x + c * u - s * v, y + s * u + c * v))
    pts = np.array(pts)
    cols = ((pts[:, 0] - origin_xy[0]) / resolution).astype(int)
    rows = ((pts[:, 1] - origin_xy[1]) / resolution).astype(int)
    ok = (rows >= 0) & (rows < mask.shape[0]) & (cols >= 0) & (cols < mask.shape[1])
    mask[rows[ok], cols[ok]] = True
    return mask


def point_under_head(px, py, pose, x_min, x_max, half_width, margin=0.0):
    x, y, yaw = pose
    dx, dy = px - x, py - y
    u = math.cos(yaw) * dx + math.sin(yaw) * dy
    v = -math.sin(yaw) * dx + math.cos(yaw) * dy
    return (x_min - margin) <= u <= (x_max + margin) and abs(v) <= half_width + margin




def edge_loops(grid, resolution, origin_xy, start_xy, half_width=0.45, spacing=0.35, min_length=1.0,
               occ_thresh=50):
    """Wall-following passes: loops along the edge of the floor the robot can drive on with its side
    parallel to walls and furniture (half_width from them), cleaning the strip the lanes leave
    because lane ends must keep room to turn. Returns a list of loops, each a list of (x, y, yaw),
    ordered nearest-first from start_xy."""
    reach = reachable_centres(grid, resolution, half_width, occ_thresh, seed_xy=start_xy, origin_xy=origin_xy)
    edge = reach & ~ndimage.binary_erosion(reach, structure=np.ones((3, 3)))
    rr, cc = np.nonzero(edge)
    if len(rr) == 0:
        return []
    pts = np.stack([origin_xy[0] + (cc + 0.5) * resolution, origin_xy[1] + (rr + 0.5) * resolution], 1)
    # thin to roughly `spacing` apart
    keep, taken = [], np.zeros(len(pts), bool)
    for i in np.argsort(pts[:, 0] * 1000 + pts[:, 1]):
        if taken[i]:
            continue
        keep.append(i)
        taken |= np.hypot(*(pts - pts[i]).T) < spacing * 0.9
    pts = pts[keep]
    # chain nearest neighbours into loops; a gap larger than 2.5 spacings starts a new loop
    left = list(range(len(pts)))
    loops = []
    while left:
        cur = [left.pop(0)]
        while left:
            d = np.hypot(*(pts[left] - pts[cur[-1]]).T)
            j = int(np.argmin(d))
            if d[j] > 2.5 * spacing:
                break
            cur.append(left.pop(j))
        loop = pts[cur]
        length = float(np.hypot(*np.diff(loop, axis=0).T).sum()) if len(loop) > 1 else 0.0
        if length >= min_length:
            loops.append(loop)
    out, pos = [], np.asarray(start_xy, float)
    while loops:
        j = int(np.argmin([np.hypot(*(lp - pos).T).min() for lp in loops]))
        lp = loops.pop(j)
        k = int(np.argmin(np.hypot(*(lp - pos).T)))
        if math.dist(lp[0], lp[-1]) < 2.5 * spacing:      # closed loop: start where we are nearest
            lp = np.concatenate([lp[k:], lp[:k + 1]])
        elif k > len(lp) // 2:
            lp = lp[::-1]
        poses = [(float(x), float(y), math.atan2(lp[min(i + 1, len(lp) - 1)][1] - y, lp[min(i + 1, len(lp) - 1)][0] - x)
                  if i + 1 < len(lp) else math.atan2(y - lp[i - 1][1], x - lp[i - 1][0]))
                 for i, (x, y) in enumerate(lp)]
        out.append(poses)
        pos = lp[-1]
    return out
