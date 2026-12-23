"""Exploration, table detection, table wiping and floor coverage in the offline simulator."""
import math
import pathlib
import shutil
import subprocess
import tempfile

import numpy as np
import pytest
import yaml

from cleaning_robot_showcase.coverage import cleanable_area, edge_loops, paint_footprint, plan_coverage, \
    reachable_centres
from cleaning_robot_showcase.surfaces import SurfaceGrid, find_surfaces
from cleaning_robot_showcase.table_wiping import TableCoverage, move_is_clear, park_candidates, plan_strokes
from explore_sim import explore
from sim_utils import camera_points, map_grid, world_boxes

PKG = pathlib.Path(__file__).resolve().parent.parent
SRC = PKG.parent


def test_exploration_maps_the_apartment():
    known, truth, res, goals, travel = explore()
    lo, hi = int((-3.94 + 4.6) / res), int((3.94 + 4.6) / res)
    inside = np.zeros_like(truth, bool)
    inside[lo:hi, lo:int((5.94 + 4.6) / res)] = True
    free = (truth == 0) & inside
    assert ((known == 0) & free).sum() / free.sum() > 0.93
    assert goals < 40


def _detect():
    boxes, g = world_boxes(), SurfaceGrid()
    path = [(0, 0), (-1, 1.5), (-2, -1.5), (-1, -2.5), (-2.8, 1.8), (0.5, 2.5), (2.2, 0), (3.0, -0.5),
            (4.8, 0), (5.0, 2.2), (2.6, 2.6), (4.0, -2.6), (2.5, -1.8), (4.6, -1.4), (2.6, -2.8)]
    for x, y in path:
        for yaw in np.linspace(0, 2 * math.pi, 8, endpoint=False):
            g.add(camera_points((x, y, yaw), boxes))
    return find_surfaces(g)


def _near(surfaces, xy, tol=0.15):
    return [s for s in surfaces if math.dist(s["center"], xy) < tol]


def test_camera_finds_tables_and_skips_seats():
    s = _detect()
    island = _near(s, (3.8, 1.2))
    assert len(island) == 1 and abs(island[0]["height"] - 0.96) < 0.02
    assert abs(island[0]["size"][0] - 1.8) < 0.1 and abs(island[0]["size"][1] - 1.0) < 0.1
    ottoman = _near(s, (-2.2, 0.4))
    assert len(ottoman) == 1 and not ottoman[0]["seat"] and abs(ottoman[0]["height"] - 0.42) < 0.02
    sofa = _near(s, (-3.45, 0.4), 0.2)
    assert sofa and all(x["seat"] for x in sofa)                     # backrest -> seat, not wiped
    tv = _near(s, (-1.30, 3.72), 0.2)                                # whole unit, not split by the TV
    assert tv and tv[0]["objects"]                                   # the TV standing on it is avoided


@pytest.fixture(scope="module")
def arm_model():
    if shutil.which("xacro") is None:
        pytest.skip("xacro not installed")
    from cleaning_robot_showcase.kinematics import ArmModel
    desc = SRC / "cleaning_robot_description"
    tmp = pathlib.Path(tempfile.mkdtemp())
    for f in (desc / "urdf").glob("*.xacro"):
        t = f.read_text().replace("$(find cleaning_robot_description)", str(desc))
        (tmp / f.name).write_text(t.replace("$(find cleaning_robot_gazebo)", str(SRC / "cleaning_robot_gazebo")))
    out = subprocess.run(["xacro", str(tmp / "robot.urdf.xacro"), "use_ros2_control:=false", "sim_mode:=true"],
                         capture_output=True, text=True, check=True)
    return ArmModel(out.stdout)


@pytest.mark.parametrize("surface, min_pct", [
    ({"center": [3.8, 1.2], "size": [1.8, 1.0], "yaw": 0.0, "height": 0.96, "objects": []}, 70),   # island, 1 m deep
    ({"center": [-2.2, 0.4], "size": [0.9, 0.6], "yaw": 0.0, "height": 0.42, "objects": []}, 90),  # ottoman
])
def test_whole_table_is_wiped(arm_model, surface, min_pct):
    grid, res, org = map_grid()
    stow = yaml.safe_load((PKG / "config" / "arm_poses.yaml").read_text())["poses"]["stow"]
    cov = TableCoverage(surface)
    parks = park_candidates(surface, grid, res, org)
    assert len(parks) >= 4
    for _, _, park, _ in parks:
        plan = plan_strokes(arm_model, surface, park, cov, np.array(stow, float))
        if plan is None:
            continue
        rest = [plan["lift"]] + list(stow[1:])
        assert move_is_clear(arm_model, rest, plan["via_in"], surface["height"], plan["edge_x"])
        cov.wipe(plan["xy"])
    assert cov.percent() >= min_pct


def test_floor_lanes_plus_wall_passes_cover_the_floor():
    grid, res, org = map_grid()
    lanes, _ = plan_coverage(grid, res, org, (0.0, 0.0), 0.66, 0.45, min_segment=0.8)
    loops = edge_loops(grid, res, org, lanes[-1][1])
    clean = cleanable_area(reachable_centres(grid, res, 0.45, seed_xy=(0, 0), origin_xy=org), res, 0.25)
    cov = np.zeros_like(clean)
    pts = [(0.0, 0.0)] + [p for lane in lanes for p in lane] + [p[:2] for lp in loops for p in lp]
    for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
        yaw = math.atan2(y1 - y0, x1 - x0)
        for t in np.linspace(0, 1, max(2, int(math.dist((x0, y0), (x1, y1)) / 0.05))):
            paint_footprint(cov, res, org, (x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, yaw), 0.0, 0.35, 0.25)
    assert (cov & clean).sum() / clean.sum() > 0.95


def test_furniture_candidates_find_ottoman_and_island():
    """After mapping, the camera is sent to every furniture-like obstacle: the ottoman and the
    kitchen island must both be on that list, each with a reachable viewing spot ~1 m away."""
    import math as _m
    import yaml
    from explore_sim import explore
    from cleaning_robot_showcase.explorer import furniture_candidates, view_point
    from sim_utils import PKG
    known, _, res, _, _ = explore()
    org = tuple(yaml.safe_load((PKG / "maps" / "showcase_apartment.yaml").read_text())["origin"][:2])
    cands = furniture_candidates(known, res, org)
    for target in [(-2.20, 0.40), (3.80, 1.20)]:           # ottoman, island
        c = min(cands, key=lambda c: _m.dist(c[:2], target))
        assert _m.dist(c[:2], target) < 0.4
        vp = view_point(known, res, org, (0.0, 0.0), c[:2])
        assert vp is not None and 0.8 <= _m.dist(vp[:2], c[:2]) <= 1.4


def test_lanes_cover_every_room_whatever_the_start():
    """The 0.66 m lane clearance closes doorways; lanes must still go in every room the robot can
    drive to, even when floor cleaning starts in a narrow spot between rooms."""
    import yaml
    from explore_sim import explore
    from sim_utils import PKG
    known, _, res, _, _ = explore()
    org = tuple(yaml.safe_load((PKG / "maps" / "showcase_apartment.yaml").read_text())["origin"][:2])
    free = np.argwhere(known == 0)
    rng = np.random.default_rng(1)
    for r, c in free[rng.choice(len(free), 25)]:
        xy = (org[0] + (c + 0.5) * res, org[1] + (r + 0.5) * res)
        lanes, _ = plan_coverage(known, res, org, xy, 0.66, 0.45, min_segment=0.8, drive_radius=0.45)
        length = sum(math.dist(a, b) for a, b in lanes)
        assert length > 50, f"only {length:.0f} m of lanes from {xy}"


def test_tables_survive_stray_points():
    """Long wiping sessions put the arm and sponge over a table and add depth errors at edges. The
    old min/max grid lost a cell for good on one stray point, so the island vanished; with the
    height histogram the table must stay whole."""
    from sim_utils import camera_points, CAM
    from cleaning_robot_showcase.surfaces import SurfaceGrid, find_surfaces
    boxes, g = world_boxes(), SurfaceGrid()
    cam = dict(CAM, w=240, h=135)
    rng = np.random.default_rng(3)
    for k in range(40):                                  # 40 frames around the island
        x, yaw = (2.7, 0.0) if k % 2 else (4.9, math.pi)
        p = camera_points((x, 1.2 + rng.uniform(-0.3, 0.3), yaw), boxes, cam)
        p[:, 2] += rng.normal(0, 0.003, len(p))         # depth noise
        g.add(p)
        # arm / sponge over the top in every frame: a blob 5-25 cm above it somewhere on the island
        cx, cy = rng.uniform(3.0, 4.6), rng.uniform(0.8, 1.6)
        arm = np.column_stack([cx + rng.normal(0, 0.05, 60), cy + rng.normal(0, 0.05, 60),
                               0.96 + rng.uniform(0.05, 0.25, 60)])
        g.add(arm)
        stray = np.column_stack([rng.uniform(2.9, 4.7, 30), rng.uniform(0.7, 1.7, 30), rng.uniform(0.4, 1.4, 30)])
        g.add(stray)
    island = [s for s in find_surfaces(g) if math.dist(s["center"], (3.8, 1.2)) < 0.2]
    assert len(island) == 1
    assert abs(island[0]["size"][0] - 1.8) < 0.15 and abs(island[0]["size"][1] - 1.0) < 0.15
    assert abs(island[0]["height"] - 0.96) < 0.02


def test_camera_visits_find_every_table_including_wall_furniture():
    """After mapping the robot looks at every furniture candidate (free-standing and against a wall)
    from ~1.35 m. From those visits alone every table must be found, the sofa and armchair must be
    seats, and the TV on the TV unit must be marked as an object to keep the arm away from."""
    import yaml
    from explore_sim import explore
    from sim_utils import PKG, camera_points, CAM
    from cleaning_robot_showcase.explorer import furniture_candidates, view_point
    from cleaning_robot_showcase.surfaces import SurfaceGrid, find_surfaces
    known, _, res, _, _ = explore()
    org = tuple(yaml.safe_load((PKG / "maps" / "showcase_apartment.yaml").read_text())["origin"][:2])
    boxes, cam, rng = world_boxes(), dict(CAM, w=480, h=270), np.random.default_rng(0)
    g, pose = SurfaceGrid(), (0.0, 0.0)
    for c in furniture_candidates(known, res, org):
        vp = view_point(known, res, org, pose, c[:2])
        if vp is None:
            continue
        for _ in range(6):                               # frames during the stop, 1 in 4 points like the node
            v = (vp[0] + rng.normal(0, 0.01), vp[1] + rng.normal(0, 0.01), vp[2] + rng.normal(0, 0.01))
            p = camera_points(v, boxes, cam)[rng.integers(4)::4]
            cs, sn = math.cos(v[2]), math.sin(v[2])
            bx, by = cs * (p[:, 0] - v[0]) + sn * (p[:, 1] - v[1]), -sn * (p[:, 0] - v[0]) + cs * (p[:, 1] - v[1])
            g.add(p[~((bx > -0.40) & (bx < 0.65) & (np.abs(by) < 0.42))])
        pose = vp[:2]
    s = find_surfaces(g)
    for name, xy, h in [("ottoman", (-2.2, 0.4), 0.42), ("island", (3.8, 1.2), 0.96), ("sideboard", (5.74, -1.4), 0.80),
                        ("tv_unit", (-1.3, 3.72), 0.50), ("cabinet", (2.6, -3.74), 0.85), ("counter", (3.6, 3.68), 0.96)]:
        m = _near(s, xy, 0.5)
        assert len(m) == 1 and not m[0]["seat"] and abs(m[0]["height"] - h) < 0.03, name
    assert _near(s, (-1.3, 3.72), 0.5)[0]["objects"]                       # the TV
    for name, xy in [("sofa", (-3.45, 0.4)), ("armchair", (-3.15, -2.95))]:
        assert all(x["seat"] for x in _near(s, xy, 0.5)), name
