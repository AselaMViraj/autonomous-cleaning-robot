#!/usr/bin/env python3
"""Regenerates config/arm_poses.yaml: joint targets for the lift + PiPER showcase motions.

Numeric IK (scipy least-squares on yourdfpy forward kinematics) on the robot's own URDF,
so the poses always match the model. Every pose and every move between poses is checked against
the robot enclosure and the furniture with the arm meshes (sampled points): the script exits with
an error if anything would touch. Run it after changing the arm mount, the enclosure, the
furniture heights in gen_showcase_world.py or the parking distances in coverage.py.

    pip install xacro yourdfpy scipy pyyaml
    python3 tools/gen_arm_poses.py
"""
import pathlib
import subprocess
import sys
import tempfile

import numpy as np
import yaml
import trimesh
import yourdfpy
from scipy.optimize import least_squares

HERE = pathlib.Path(__file__).resolve().parent
SRC = HERE.parent.parent
DESC = SRC / "cleaning_robot_description"


def build_urdf():
    tmp = pathlib.Path(tempfile.mkdtemp())
    for f in (DESC / "urdf").glob("*.xacro"):
        t = f.read_text().replace("$(find cleaning_robot_description)", str(DESC))
        t = t.replace("$(find cleaning_robot_gazebo)", str(SRC / "cleaning_robot_gazebo"))
        (tmp / f.name).write_text(t)
    out = subprocess.run(["xacro", str(tmp / "robot.urdf.xacro"), "use_ros2_control:=false", "sim_mode:=true"],
                         capture_output=True, text=True)
    if out.returncode:
        sys.exit(out.stderr)
    path = tmp / "sim.urdf"
    path.write_text(out.stdout)
    return str(path)



URDF = build_urdf()
u = yourdfpy.URDF.load(URDF, load_meshes=False, build_scene_graph=True)
J = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
lo = np.array([u.joint_map[j].limit.lower for j in J])
hi = np.array([u.joint_map[j].limit.upper for j in J])
lo[2] = max(lo[2], -2.96)
hi[2] = -0.02

# ---------------------------------------------------------------- geometry (base_link frame)
ARM = ["link1", "link2", "link3", "link4", "link5", "link6", "gripper_base", "link7", "link8", "sponge_link"]
BODY_TOP = 0.081 + 0.265                        # enclosure (cleaning_robot_description/tools/gen_enclosure.py)
TOWER = (0.081 + 0.975, 0.10, 0.15)             # top z, front x, half width
# The stowed gripper points forward past the bumper; it must stay inside this narrow "tab" of the
# Nav2 footprint (config/nav2_params_sim.yaml): x up to ARM_TAB[0], |y| up to ARM_TAB[1]
ARM_TAB = (0.60, 0.09)
BUMPER_X = 0.43
# Furniture seen from the parked robot (coverage.SURFACES park poses): near edge x, half width y, top z
ISLAND = dict(edge=0.42, half_y=0.90, top=0.96)      # worktop overhangs the body (0.47) by 5 cm
OTTOMAN = dict(edge=0.45, half_y=0.30, top=0.42)


def arm_points():
    out = {}
    for ln in ARM:
        pts = []
        for v in u.link_map[ln].visuals:
            g = v.geometry
            if g.mesh is not None:
                m = trimesh.load(g.mesh.filename.replace("package://cleaning_robot_description", str(DESC)), force="mesh")
            elif g.box is not None:
                m = trimesh.creation.box(g.box.size)
            else:
                continue
            p = m.vertices
            if len(p) > 600:
                p = p[np.random.default_rng(0).choice(len(p), 600, replace=False)]
            p = np.vstack([p, trimesh.bounds.corners(m.bounds)])
            pts.append(trimesh.transform_points(p, v.origin if v.origin is not None else np.eye(4)))
        out[ln] = np.vstack(pts)
    return out


PTS = arm_points()


def cfg(lift, q):
    c = {"arm_mount_joint": float(lift), "joint7": 0.03, "joint8": -0.03}
    c.update({j: float(v) for j, v in zip(J, q)})
    return c


def T(lift, q, link="tcp_link"):
    u.update_cfg(cfg(lift, q))
    return u.get_transform(link, "base_link")


def points(lift, q, skip=()):
    u.update_cfg(cfg(lift, q))
    return np.vstack([trimesh.transform_points(p, u.get_transform(ln, "base_link")) for ln, p in PTS.items() if ln not in skip])


def problems(lift, q, surface=None, stowed=False, touching=False):
    """List of what this arm configuration would hit."""
    P = points(lift, q, skip=("sponge_link", "link7", "link8", "gripper_base") if touching else ())
    bad = []
    if ((P[:, 2] < BODY_TOP + 0.01) & (P[:, 0] > -0.34) & (P[:, 0] < 0.43) & (np.abs(P[:, 1]) < 0.37)).any():
        bad.append("enclosure body")
    if ((P[:, 0] < TOWER[1] + 0.01) & (np.abs(P[:, 1]) < TOWER[2] + 0.01) & (P[:, 2] < TOWER[0] + 0.01)).any():
        bad.append("tower")
    if stowed:
        F = P[P[:, 0] > BUMPER_X]
        if len(F) and (F[:, 0].max() > ARM_TAB[0] or np.abs(F[:, 1]).max() > ARM_TAB[1]):
            bad.append(f"outside the footprint tab (x {F[:, 0].max():.3f}, y {np.abs(F[:, 1]).max():.3f})")
    if surface is not None:
        s = surface
        hit = (P[:, 0] > s["edge"] - 0.01) & (np.abs(P[:, 1]) < s["half_y"]) & (P[:, 2] < s["top"] + (0.003 if touching else 0.015))
        if hit.any():
            bad.append(f"surface ({hit.sum()} pts, lowest {P[hit, 2].min():.3f})")
    return bad


def check_move(lift0, q0, lift1, q1, surface=None, steps=25, touching=False):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    for t in np.linspace(0, 1, steps):
        b = problems(lift0 + t * (lift1 - lift0), q0 + t * (q1 - q0), surface, touching=touching)
        if b:
            return f"at {t:.2f}: {', '.join(b)}"
    return None


def ik(lift, pos, zdir, seed, xdir=None):
    def f(q):
        t = T(lift, q)
        r = list(t[:3, 3] - pos) + (list(0.3 * (t[:3, 2] - zdir)) if zdir is not None else [])
        if xdir is not None:
            r += list(0.3 * (t[:3, 0] - xdir))
        r += list(0.002 * (q - seed))           # stay close to the previous solution -> smooth path
        return r
    best = None
    seeds = [seed] + [lo + (hi - lo) * np.random.default_rng(k).random(6) for k in range(12)]
    for s in seeds:
        r = least_squares(f, np.clip(s, lo + 1e-3, hi - 1e-3), bounds=(lo, hi))
        e = np.linalg.norm(T(lift, r.x)[:3, 3] - pos)
        if best is None or e < best[0]:
            best = (e, r.x)
        if e < 1e-3 and s is seed:
            break
    return best


DOWN = np.array([0, 0, -1.0])
FWD = np.array([1.0, 0, 0])
# Rest pose (as on the real robot): upper arm up, forearm folded down in front of it, gripper
# pointing forward and about 35 deg down at the floor ahead. It reaches ~13 cm past the bumper at
# ~0.55 m height (covered by the footprint tab). Clear of the tower and the body at every lift
# height, so the lift moves in this pose.
STOW_Q = np.array([0, 1.2, -0.02, 0, -0.39, 0])
STOW_LIFT = 0.05
HOVER = 0.08                                     # sponge height above the surface before/after wiping


def wipe_strokes(lift, z, xs, ylim, n=9):
    """hover above the first stroke, touch down + zig-zag strokes + lift off, hover"""
    e, hover = ik(lift, np.array([xs[0], -ylim, z + HOVER]), DOWN, STOW_Q)
    pts, seed = [(lift, hover, e)], hover
    for k, x in enumerate(xs):
        ys = np.linspace(-ylim, ylim, n) if k % 2 == 0 else np.linspace(ylim, -ylim, n)
        for y in ys:
            e, q = ik(lift, np.array([x, y, z]), DOWN, seed)
            pts.append((lift, q, e))
            seed = q
    e, q = ik(lift, np.array([xs[-1], ys[-1], z + HOVER]), DOWN, seed)
    pts.append((lift, q, e))
    return pts


def path_to_stow(lift, start, surf, z):
    """Collision-free joint-space route start -> STOW_Q (lift fixed): direct, via a point above the
    near edge, or first folding the wrist up behind the bumper ("tuck"). Returns the poses in between."""
    def ok(chain):
        qs = [start] + chain + [STOW_Q]
        return all(check_move(lift, a, lift, b, surf, steps=20) is None for a, b in zip(qs[:-1], qs[1:]))
    if ok([]):
        return []
    vias = []
    for dx, dz in ((0.42, 0.20), (0.40, 0.25), (0.44, 0.15), (0.38, 0.30)):
        for zdir in (None, DOWN):
            e, v = ik(lift, np.array([dx, 0.0, z + dz]), zdir, start)
            if e < 0.02 and not problems(lift, v, surf):
                vias.append(v)
    for v in vias:
        if ok([v]):
            return [v]
    tucks = [np.array([0, q2, q3, 0, q5, 0]) for q2 in (1.5, 1.4, 1.6, 1.3) for q3 in (-0.02, -0.3, -0.6)
             for q5 in np.linspace(-1.2, 1.2, 13)]
    tucks = [t for t in tucks if not problems(lift, t, surf, stowed=True)]
    tucks.sort(key=lambda t: np.abs(t - STOW_Q).sum())
    for t in tucks:
        if check_move(lift, t, lift, STOW_Q, surf, steps=20) is not None:
            continue
        for chain in ([t], *[[v, t] for v in vias]):
            if ok(chain):
                return chain
    return None


failures = []


def need(ok, what):
    print(("  ok   " if ok is None else "  FAIL ") + what + ("" if ok is None else f": {ok}"))
    if ok is not None:
        failures.append(what)


ISL_LIFT, OTT_LIFT = 0.55, 0.03
e, hello = ik(0.30, np.array([0.62, 0.0, 1.05]), FWD, STOW_Q)
print(f"hello: error {e * 1000:.1f} mm")

print("stow inside the robot outline at every lift height:")
for lift in np.linspace(0.0, 0.55, 12):
    b = problems(lift, STOW_Q, stowed=True)
    need(", ".join(b) or None, f"stow at lift {lift:.2f}")
need(", ".join(problems(ISL_LIFT, STOW_Q, ISLAND, stowed=True)) or None, "stowed at the top, parked at the island")
need(", ".join(problems(OTT_LIFT, STOW_Q, OTTOMAN, stowed=True)) or None, "stowed, parked at the ottoman")
print("greeting:")
need(check_move(0.30, STOW_Q, 0.30, hello), "stow -> hello")
SEQ = {}
for name, lift, z, xs, ylim, surf in (("island", ISL_LIFT, 0.995, [0.50, 0.58, 0.66], 0.25, ISLAND),
                                       ("ottoman", OTT_LIFT, 0.452, [0.54, 0.64], 0.22, OTTOMAN)):
    pts = wipe_strokes(lift, z, xs, ylim)
    errs = [p[2] * 1000 for p in pts]
    print(f"{name}: {len(pts)} points, max IK error {max(errs):.1f} mm (point {int(np.argmax(errs))})")
    if max(errs) > 15:
        failures.append(f"{name} IK error")
    hover_in, hover_out = pts[0][1], pts[-1][1]
    into = path_to_stow(lift, hover_in, surf, z)
    out = path_to_stow(lift, hover_out, surf, z)
    need(None if into is not None else "no route found", f"{name}: stow -> hover ({len(into or [])} intermediate poses)")
    need(None if out is not None else "no route found", f"{name}: hover -> stow ({len(out or [])} intermediate poses)")
    need(check_move(lift, pts[0][1], lift, pts[1][1], surf, touching=True), f"{name}: hover -> touch down")
    for a, b in zip(pts[1:-2], pts[2:-1]):
        r = check_move(lift, a[1], lift, b[1], surf, steps=5, touching=True)
        if r:
            need(r, f"{name}: stroke")
            break
    else:
        need(None, f"{name}: strokes (arm clear of the surface except the sponge)")
    need(check_move(lift, pts[-2][1], lift, pts[-1][1], surf, touching=True), f"{name}: lift off -> hover")
    need(check_move(STOW_LIFT, STOW_Q, lift, STOW_Q), f"{name}: lift {STOW_LIFT} -> {lift} stowed")
    SEQ[name] = (lift, surf, list(reversed(into or [])) + [hover_in], [p[1] for p in pts[1:-1]], [hover_out] + (out or []))
if failures:
    sys.exit("NOT written - fix: " + "; ".join(failures))


def sq(lift, qs):
    return [[round(float(lift), 4)] + [round(float(v), 4) for v in q] for q in qs]


data = {"joints": ["arm_mount_joint"] + J,
        "poses": {"stow": [STOW_LIFT] + [round(float(v), 4) for v in STOW_Q],
                  "hello": [0.30] + [round(float(v), 4) for v in hello]},
        "sequences": {f"{n}_wipe": {"surface_height": v[1]["top"], "approach": sq(v[0], v[2]),
                                    "points": sq(v[0], v[3]), "retreat": sq(v[0], v[4])} for n, v in SEQ.items()}}
out_path = HERE.parent / "config" / "arm_poses.yaml"
with open(out_path, "w") as f:
    f.write("# Lift + PiPER joint targets for the showcase, generated by tools/gen_arm_poses.py (numeric IK on the\n"
            "# robot URDF, collision-checked against the enclosure and furniture). Order: arm_mount_joint (lift, m),\n"
            "# joint1..joint6 (rad). Sequences: approach (from stow to hover), points (touch down, strokes,\n"
            "# lift off), retreat (hover back to stow).\n")
    yaml.safe_dump(data, f, default_flow_style=None, sort_keys=False, width=160)
print("wrote", out_path)
