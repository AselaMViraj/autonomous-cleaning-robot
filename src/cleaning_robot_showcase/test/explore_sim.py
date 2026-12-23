"""Runs frontier exploration in the offline simulator (lidar ray casting, robot jumps to each goal)."""
import math

import numpy as np

from cleaning_robot_showcase.explorer import next_goal
from sim_utils import lidar_scan, map_grid, world_boxes


def explore(max_goals=80):
    B = world_boxes(collision_only=True)
    truth, res, org = map_grid()
    H, W = truth.shape
    known = np.full(truth.shape, -1, np.int16)

    def sense(pose):
        o, a, r = lidar_scan(pose, B, n=380, fov=3.316)
        for ang, dist in zip(a, r):
            L = min(dist, 12.0)
            t = np.arange(0, L, res / 2)
            c = ((o[0] + t * math.cos(ang) - org[0]) / res).astype(int)
            rr = ((o[1] + t * math.sin(ang) - org[1]) / res).astype(int)
            ok = (rr >= 0) & (rr < H) & (c >= 0) & (c < W)
            sel = known[rr[ok], c[ok]] != 100
            known[rr[ok][sel], c[ok][sel]] = 0
            if np.isfinite(dist):
                c1, r1 = int((o[0] + dist * math.cos(ang) - org[0]) / res), int((o[1] + dist * math.sin(ang) - org[1]) / res)
                if 0 <= r1 < H and 0 <= c1 < W:
                    known[r1, c1] = 100

    pose, travel, goals, blacklist = (0.0, 0.0, 0.0), 0.0, 0, []
    for yaw in np.linspace(0, 2 * math.pi, 4, endpoint=False):
        sense((0.0, 0.0, yaw))
    while goals < max_goals:
        g = next_goal(known, res, org, pose[:2], blacklist=blacklist)
        if g is None:
            break
        (gx, gy, gyaw), frontier = g
        travel += math.dist((gx, gy), pose[:2])
        pose = (gx, gy, gyaw)
        goals += 1
        blacklist.append(frontier)                 # what the mission does: never pick a visited frontier twice
        for yaw in np.linspace(gyaw, gyaw + 2 * math.pi, 4, endpoint=False):
            sense((gx, gy, yaw))
    return known, truth, res, goals, travel
