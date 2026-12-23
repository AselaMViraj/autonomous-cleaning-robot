"""Plans wiping a whole table top with the arm (pure numpy, no ROS).

For a detected surface (rectangle + height, see surfaces.py):
  1. park_candidates: parking spots all around it, one per arm-width slot on every side, where the
     robot fits on the map (sides against a wall or blocked by other furniture are skipped)
  2. plan_strokes: at a parked spot, zig-zag rows of sponge positions over the part of the top the
     arm can reach, skipping what was already wiped from another spot and anything standing on
     the table; every position is solved with inverse kinematics on the robot's URDF and checked
     so the arm stays above the top and clear of the robot body
  3. TableCoverage keeps track of which parts of each top were wiped (for the progress display)
"""
import math

import numpy as np

PARK_DIST = 0.46        # base_link to the table edge when parked (bumper at 0.426)
APPROACH = 0.35         # Nav2 drives to this much further back; the rest is a slow straight drive
SWATH = 0.48            # table edge length wiped from one parking spot
ROW_STEP = 0.06         # sponge 9 x 6 cm
SPONGE_ABOVE_TOP = 0.035  # tcp height above the surface when the sponge touches it
SHOULDER_AT_LIFT0 = 0.586  # PiPER joint2 height above the floor with the lift at 0
BODY_TOP = 0.346        # enclosure top (arm must stay above it)
FOOTPRINT = (-0.34, 0.43, 0.375)  # x_min, x_max, half width of the robot (enclosure)


def lift_for(top):
    """Lift height putting the shoulder ~18 cm above the surface (best reach, folded arm clears it)."""
    return float(np.clip(top + 0.18 - SHOULDER_AT_LIFT0, 0.0, 0.55))


def sides(s):
    """The 4 edges of a surface rectangle: midpoint, outward normal, direction along, length, depth."""
    c = np.array(s["center"], float)
    ca, sa = math.cos(s["yaw"]), math.sin(s["yaw"])
    u, v = np.array([ca, sa]), np.array([-sa, ca])
    L, W = s["size"]
    out = []
    for normal, along, length, depth in ((v, u, L, W), (-v, -u, L, W), (u, -v, W, L), (-u, v, W, L)):
        half = (W if length == L else L) / 2
        out.append(dict(mid=c + normal * half, normal=normal, along=along, length=length, depth=depth))
    return out


def footprint_free(grid, res, origin, pose, margin=0.03, occ=50):
    """True if the robot rectangle at pose covers only known free cells."""
    x, y, yaw = pose
    x0, x1, hw = FOOTPRINT
    ca, sa = math.cos(yaw), math.sin(yaw)
    for u in np.arange(x0 - margin, x1 + margin + 1e-6, res / 2):
        for v in np.arange(-hw - margin, hw + margin + 1e-6, res / 2):
            c = int((x + ca * u - sa * v - origin[0]) / res)
            r = int((y + sa * u + ca * v - origin[1]) / res)
            if not (0 <= r < grid.shape[0] and 0 <= c < grid.shape[1]) or not (0 <= grid[r, c] < occ):
                return False
    return True


def park_candidates(s, grid, res, origin):
    """[(side_index, slot_offset_along, park_pose, standoff_pose)] around the surface."""
    out = []
    for i, sd in enumerate(sides(s)):
        n = max(1, math.ceil((sd["length"] - 0.06) / SWATH))
        for k in range(n):
            off = (k - (n - 1) / 2) * (sd["length"] / n)
            p = sd["mid"] + sd["along"] * off + sd["normal"] * PARK_DIST
            yaw = math.atan2(-sd["normal"][1], -sd["normal"][0])
            park = (float(p[0]), float(p[1]), yaw)
            st = p + sd["normal"] * APPROACH
            stand = (float(st[0]), float(st[1]), yaw)
            # the park spot itself may touch the table's body (its edge is under the top): check the
            # rear part there, and the whole robot at the standoff
            if footprint_free(grid, res, origin, stand, margin=0.05) and _rear_free(grid, res, origin, park):
                out.append((i, off, park, stand))
    return out


def _rear_free(grid, res, origin, pose):
    x, y, yaw = pose
    ca, sa = math.cos(yaw), math.sin(yaw)
    for u in np.arange(FOOTPRINT[0], 0.25, res / 2):
        for v in np.arange(-FOOTPRINT[2], FOOTPRINT[2] + 1e-6, res / 2):
            c = int((x + ca * u - sa * v - origin[0]) / res)
            r = int((y + sa * u + ca * v - origin[1]) / res)
            if not (0 <= r < grid.shape[0] and 0 <= c < grid.shape[1]) or not (0 <= grid[r, c] < 50):
                return False
    return True


def to_robot(pts_xy, pose):
    x, y, yaw = pose
    ca, sa = math.cos(yaw), math.sin(yaw)
    d = np.asarray(pts_xy, float) - [x, y]
    return np.stack([d[:, 0] * ca + d[:, 1] * sa, -d[:, 0] * sa + d[:, 1] * ca], 1)


def to_map(pts_xy, pose):
    x, y, yaw = pose
    ca, sa = math.cos(yaw), math.sin(yaw)
    p = np.asarray(pts_xy, float)
    return np.stack([x + p[:, 0] * ca - p[:, 1] * sa, y + p[:, 0] * sa + p[:, 1] * ca], 1)


class TableCoverage:
    """Which parts of a table top were wiped (2 cm cells in the table's own frame)."""

    def __init__(self, s, cell=0.02):
        self.s, self.cell = s, cell
        self.nu = max(1, int(s["size"][0] / cell))
        self.nv = max(1, int(s["size"][1] / cell))
        self.done = np.zeros((self.nv, self.nu), bool)
        self.blocked = np.zeros_like(self.done)
        for ox, oy, _ in s.get("objects", []):
            self._mark(self.blocked, [(ox, oy)], 0.10)

    def _local(self, pts):
        c = np.array(self.s["center"])
        ca, sa = math.cos(self.s["yaw"]), math.sin(self.s["yaw"])
        d = np.asarray(pts, float) - c
        return np.stack([d[:, 0] * ca + d[:, 1] * sa, -d[:, 0] * sa + d[:, 1] * ca], 1)

    def _mark(self, arr, pts, radius):
        if len(pts) == 0:
            return
        loc = self._local(pts)
        uu = (np.arange(self.nu) + 0.5) * self.cell - self.s["size"][0] / 2
        vv = (np.arange(self.nv) + 0.5) * self.cell - self.s["size"][1] / 2
        U, V = np.meshgrid(uu, vv)
        for u, v in loc:
            arr |= (U - u) ** 2 + (V - v) ** 2 <= radius ** 2

    def wipe(self, pts_map, radius=0.045):
        self._mark(self.done, pts_map, radius)

    def is_done(self, pt_map, radius=0.03):
        loc = self._local([pt_map])[0]
        c = int((loc[0] + self.s["size"][0] / 2) / self.cell)
        r = int((loc[1] + self.s["size"][1] / 2) / self.cell)
        k = max(1, int(radius / self.cell))
        win = self.done[max(0, r - k):r + k + 1, max(0, c - k):c + k + 1]
        return win.size > 0 and win.all()

    def is_blocked(self, pt_map):
        loc = self._local([pt_map])[0]
        c = int((loc[0] + self.s["size"][0] / 2) / self.cell)
        r = int((loc[1] + self.s["size"][1] / 2) / self.cell)
        return 0 <= r < self.nv and 0 <= c < self.nu and self.blocked[r, c]

    def percent(self):
        free = ~self.blocked
        return 100.0 * float((self.done & free).sum()) / max(1, int(free.sum()))


def arm_clear(model, q, top, edge_x, touching=False, objects=()):
    """Arm above the table top (where it is over the table), above the robot body and away from
    anything standing on the table (objects: robot-frame (x, y, top))."""
    T = model.fk(q, links=("link3", "link4", "link5", "link6", "gripper_base", "tcp_link"))
    for name, M in T.items():
        x, z = M[0, 3], M[2, 3]
        for ox, oy, oz in objects:
            if math.hypot(x - ox, M[1, 3] - oy) < 0.15 and z < oz + 0.08:
                return False
        if name in ("gripper_base", "tcp_link") and touching:
            continue
        if z < BODY_TOP + 0.04 and -0.36 < x < 0.45:
            return False
        if x > edge_x - 0.05 and z < top + (0.06 if name in ("gripper_base", "tcp_link") else 0.05):
            return False
    return True


def plan_strokes(model, s, park_pose, coverage, seed, max_err=0.012):
    """Zig-zag sponge positions (map xy) + joint solutions for one parked spot.
    Returns dict(lift, via_in, hover_in, points=[q...], xy=[(x, y)...], hover_out, via_out) or None."""
    top = s["height"]
    lift = lift_for(top)
    z = top + SPONGE_ABOVE_TOP
    # table rectangle in the robot frame
    corners = np.array([[s["center"][0] + math.cos(s["yaw"]) * u - math.sin(s["yaw"]) * v,
                         s["center"][1] + math.sin(s["yaw"]) * u + math.cos(s["yaw"]) * v]
                        for u, v in ((-s["size"][0] / 2, -s["size"][1] / 2), (s["size"][0] / 2, -s["size"][1] / 2),
                                     (s["size"][0] / 2, s["size"][1] / 2), (-s["size"][0] / 2, s["size"][1] / 2))])
    rc = to_robot(corners, park_pose)
    edge_x = float(np.min(rc[:, 0]))
    if not 0.30 < edge_x < 0.70:
        return None
    margin = 0.045
    xs = np.arange(edge_x + margin + 0.001, float(np.max(rc[:, 0])) - margin + 1e-6, ROW_STEP)
    ys = np.arange(-SWATH / 2, SWATH / 2 + 1e-6, ROW_STEP)
    objs = s.get("objects", [])
    objs = [(*to_robot(np.array([o[:2]]), park_pose)[0], o[2]) for o in objs]
    rows, q = [], np.asarray(seed, float)
    for k, x in enumerate(xs):
        row = []
        for y in (ys if k % 2 == 0 else ys[::-1]):
            pm = to_map(np.array([[x, y]]), park_pose)[0]
            if not _inside(rc, (x, y), margin) or coverage.is_blocked(pm) or coverage.is_done(pm):
                continue
            qs, err = model.ik(lift, [x, y, z], q)
            if err > max_err or not arm_clear(model, qs, top, edge_x, touching=True, objects=objs):
                continue
            row.append((qs, pm))
            q = qs
        if row:
            rows.append(row)
        elif rows:
            break                                       # past the arm's reach
    if not rows:
        return None
    pts = [p for row in rows for p in row]
    first, last = pts[0], pts[-1]
    out = dict(lift=lift, points=[p[0] for p in pts], xy=[p[1] for p in pts], edge_x=edge_x)
    for key, (qref, side) in (("in", (first[0], 0)), ("out", (last[0], -1))):
        tcp = model.fk(qref)["tcp_link"][:3, 3]
        hov, e1 = model.ik(lift, [tcp[0], tcp[1], z + 0.08], qref)
        via, e2 = model.ik(lift, [edge_x - 0.03, tcp[1], top + 0.24], hov)
        # hover / via are in the air: a few cm off is fine
        if e1 > 0.04 or not arm_clear(model, hov, top, edge_x, objects=objs) or \
                not arm_clear(model, via, top, edge_x, objects=objs):
            return None
        out["hover_" + key], out["via_" + key] = hov, via
    return out


def _inside(rc, p, margin):
    """Point inside the (robot-frame) rectangle rc shrunk by margin."""
    n = len(rc)
    for i in range(n):
        a, b = rc[i], rc[(i + 1) % n]
        edge = b - a
        normal = np.array([edge[1], -edge[0]]) / (np.linalg.norm(edge) or 1)
        centre = rc.mean(0)
        if (centre - a) @ normal < 0:
            normal = -normal
        if (np.asarray(p) - a) @ normal < margin:
            return False
    return True


def move_is_clear(model, q0, q1, top, edge_x, steps=10):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    return all(arm_clear(model, q0 + t * (q1 - q0), top, edge_x) for t in np.linspace(0, 1, steps))
