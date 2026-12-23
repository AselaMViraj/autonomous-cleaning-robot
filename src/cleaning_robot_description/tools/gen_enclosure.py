#!/usr/bin/env python3
"""Generates the robot enclosure meshes (meshes/enclosure_*.stl) around the aluminium frame.

All numbers are in the chassis frame (origin 81 mm above the floor, x forward) and come from
the frame CAD: frame x -0.30..0.30, y +-0.30, top 0.25; tower x -0.30..0.13, y +-0.12, top 0.95;
wheels reach y +-0.347 and show through open wheel wells; lidar at x 0.365, z 0.12, facing forward.

The lower body has an open band at lidar height on the front half, so the 190 deg lidar sees
forward and to both sides; the rear half of the band is closed (the lidar can't see backwards
anyway). Edit the numbers below and re-run:  python3 tools/gen_enclosure.py
"""
import pathlib

import trimesh
from shapely.geometry import box

OUT = pathlib.Path(__file__).resolve().parent.parent / "meshes"

BODY = dict(x=(-0.33, 0.42), y=0.365, r=0.09, z=(-0.066, 0.265))   # 15 mm above the floor, top 0.346 m
WINDOW = dict(z=(0.09, 0.155), x_from=0.30)                           # lidar at z 0.12 -> slot 0.17-0.24 m above floor
TOWER = dict(x=(-0.33, 0.10), y=0.15, r=0.04, z=(0.265, 0.975))       # lift carriage rides in front of x 0.10
BUMPER = dict(z=(-0.066, 0.02), out=0.006, x_from=0.25)
# open wheel wells so the drive wheels stay visible (wheel: centre x 0, z -0.017, radius 0.064,
# y 0.243-0.347): 20 cm long, up to 2.8 cm above the tyre
WHEEL_WELL = dict(x=(-0.10, 0.10), y_from=0.225, z_top=0.075)


def rounded(x0, x1, half_y, r):
    return box(x0 + r, -half_y + r, x1 - r, half_y - r).buffer(r, quad_segs=8)


def slab(poly, z0, z1):
    m = trimesh.creation.extrude_polygon(poly, z1 - z0)
    m.apply_translation((0, 0, z0))
    return m


def main():
    outline = rounded(BODY["x"][0], BODY["x"][1], BODY["y"], BODY["r"])
    rear = outline.intersection(box(-1, -1, WINDOW["x_from"], 1))
    w = WHEEL_WELL
    wells = box(w["x"][0], w["y_from"], w["x"][1], 1).union(box(w["x"][0], -1, w["x"][1], -w["y_from"]))
    body = trimesh.util.concatenate([
        slab(outline.difference(wells), BODY["z"][0], w["z_top"]),   # skirt with the wheel wells
        slab(outline, w["z_top"], WINDOW["z"][0]),            # rest of the skirt below the lidar slot
        slab(rear, WINDOW["z"][0], WINDOW["z"][1]),           # closed rear part of the slot band
        slab(outline, WINDOW["z"][1], BODY["z"][1]),          # top deck
    ])
    tower = slab(rounded(TOWER["x"][0], TOWER["x"][1], TOWER["y"], TOWER["r"]), *TOWER["z"])
    bump = outline.buffer(BUMPER["out"]).difference(outline.buffer(-0.01)).intersection(
        box(BUMPER["x_from"], -1, 1, 1))
    bumper = slab(bump, *BUMPER["z"])
    for name, m in (("enclosure_body", body), ("enclosure_tower", tower), ("enclosure_bumper", bumper)):
        m.export(OUT / f"{name}.stl")
        print(name, len(m.faces), "faces, bounds", m.bounds.round(3).tolist())


if __name__ == "__main__":
    main()
