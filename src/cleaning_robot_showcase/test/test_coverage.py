import math
import os

import numpy as np
from cleaning_robot_showcase.coverage import (cleanable_area, paint_footprint, plan_coverage,
                                              point_under_head)

HERE = os.path.dirname(os.path.abspath(__file__))


def load_map():
    path = os.path.join(HERE, "..", "maps", "showcase_apartment.pgm")
    with open(path, "rb") as f:
        assert f.readline().strip() == b"P5"
        w, h = map(int, f.readline().split())
        f.readline()
        img = np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w)[::-1]
    return np.where(img == 0, 100, np.where(img == 254, 0, -1)).astype(np.int16)


def test_plan_covers_the_apartment():
    grid, res, org = load_map(), 0.05, (-4.6, -4.6)
    lanes, reach = plan_coverage(grid, res, org, (0.0, 0.0), 0.66, 0.45, min_segment=0.8)   # launch defaults
    assert len(lanes) > 20
    clean = cleanable_area(reach, res, 0.25)
    cov = np.zeros_like(reach)
    pts = [(0.0, 0.0)] + [p for lane in lanes for p in lane]
    for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
        yaw = math.atan2(y1 - y0, x1 - x0)
        for t in np.linspace(0, 1, max(2, int(math.dist((x0, y0), (x1, y1)) / 0.05))):
            paint_footprint(cov, res, org, (x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, yaw), 0.0, 0.35, 0.25)
    assert (cov & clean).sum() / clean.sum() > 0.83     # lanes under 0.8 m are skipped on purpose
    for (x0, y0), (x1, y1) in lanes:                 # every lane endpoint is a reachable centre
        for x, y in ((x0, y0), (x1, y1)):
            assert reach[int((y - org[1]) / res), int((x - org[0]) / res)]


def test_head_geometry():
    assert point_under_head(0.2, 0.0, (0, 0, 0), 0.0, 0.35, 0.25)
    assert not point_under_head(-0.2, 0.0, (0, 0, 0), 0.0, 0.35, 0.25)
    assert point_under_head(0.0, 0.2, (0, 0, math.pi / 2), 0.0, 0.35, 0.25)
