"""Tiny offline simulator for tests: the showcase world as boxes, a 2D lidar and a depth camera
(ray casting). No ROS or Gazebo needed."""
import math
import pathlib
import xml.etree.ElementTree as ET

import numpy as np

PKG = pathlib.Path(__file__).resolve().parent.parent
WORLD = PKG / "worlds" / "showcase_apartment.world"


def world_boxes(collision_only=False):
    """Axis-aligned boxes (xmin, ymin, zmin, xmax, ymax, zmax) of every model; visuals by default
    (what a camera sees), collisions with collision_only (what the lidar / physics see)."""
    root = ET.parse(WORLD).getroot()
    out = []
    for model in root.iter("model"):
        name = model.get("name")
        if name.startswith("dirt") or name in ("floor", "parquet", "rug"):
            continue
        for link in model.iter("link"):
            p = [float(v) for v in link.find("pose").text.split()][:3]
            tag = "collision" if collision_only else "visual"
            for geo in link.iter(tag):
                b = geo.find("geometry/box/size")
                s = geo.find("geometry/sphere/radius")
                if b is not None:
                    sx, sy, sz = (float(v) for v in b.text.split())
                elif s is not None:
                    sx = sy = sz = 2 * float(s.text) * 0.8
                else:
                    continue
                out.append((p[0] - sx / 2, p[1] - sy / 2, p[2] - sz / 2, p[0] + sx / 2, p[1] + sy / 2, p[2] + sz / 2))
    return np.array(out)


def raycast(origin, dirs, boxes, max_range, floor=True):
    """Distance along each ray to the nearest box (or the floor z=0); inf if nothing."""
    o = np.asarray(origin, float)
    d = np.where(np.abs(dirs) < 1e-9, 1e-9, dirs)
    t1 = (boxes[None, :, :3] - o) / d[:, None, :]
    t2 = (boxes[None, :, 3:] - o) / d[:, None, :]
    tmin = np.minimum(t1, t2).max(axis=2)
    tmax = np.maximum(t1, t2).min(axis=2)
    hit = (tmax >= np.maximum(tmin, 0)) & (tmin > 1e-6)
    t = np.where(hit, tmin, np.inf).min(axis=1)
    if floor:
        tf = np.where(dirs[:, 2] < -1e-6, -o[2] / dirs[:, 2], np.inf)
        t = np.minimum(t, tf)
    t[t > max_range] = np.inf
    return t


def lidar_scan(pose, boxes, n=360, fov=2 * math.pi, max_range=12.0, height=0.201, x_off=0.365):
    x, y, yaw = pose
    o = (x + x_off * math.cos(yaw), y + x_off * math.sin(yaw), height)
    a = yaw + np.linspace(-fov / 2, fov / 2, n, endpoint=fov < 2 * math.pi)
    dirs = np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], 1)
    return o, a, raycast(o, dirs, boxes, max_range, floor=False)


# ZED on the tower (cleaning_robot_description/urdf/zed_camera.xacro): base_link (0.07, 0, 1.081), pitch 30 deg
CAM = dict(x=0.07, z=0.081 + 1.0, pitch=0.5236, hfov=1.92, w=96, h=54, far=8.0, near=0.3)


def camera_points(pose, boxes, cam=CAM):
    """Points (map frame) the depth camera sees from a robot pose."""
    x, y, yaw = pose
    o = np.array([x + cam["x"] * math.cos(yaw), y + cam["x"] * math.sin(yaw), cam["z"]])
    fx = (cam["w"] / 2) / math.tan(cam["hfov"] / 2)
    u, v = np.meshgrid(np.arange(cam["w"]) - cam["w"] / 2 + 0.5, np.arange(cam["h"]) - cam["h"] / 2 + 0.5)
    d_cam = np.stack([np.full(u.size, fx), -u.ravel(), -v.ravel()], 1)       # x fwd, y left, z up
    d_cam /= np.linalg.norm(d_cam, axis=1, keepdims=True)
    cp, sp = math.cos(cam["pitch"]), math.sin(cam["pitch"])
    pitch = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])                  # +pitch looks down
    cy, sy = math.cos(yaw), math.sin(yaw)
    yawm = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    dirs = d_cam @ (yawm @ pitch).T
    t = raycast(o, dirs, boxes, cam["far"])
    ok = np.isfinite(t) & (t > cam["near"])
    return o + dirs[ok] * t[ok, None]


def map_grid():
    """The showcase map as an occupancy grid (100 = wall, 0 = free), origin and resolution."""
    import yaml
    from PIL import Image
    meta = yaml.safe_load((PKG / "maps" / "showcase_apartment.yaml").read_text())
    img = np.array(Image.open(PKG / "maps" / meta["image"]))[::-1]
    return np.where(img == 0, 100, 0).astype(np.int16), meta["resolution"], tuple(meta["origin"][:2])
