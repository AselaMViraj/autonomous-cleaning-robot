"""Forward / inverse kinematics of the lift + PiPER straight from the robot's URDF (pure numpy/scipy).

Used at run time to plan wiping strokes for whatever table the robot finds, so no pre-computed
poses are needed. Joint order everywhere: arm_mount_joint (lift, m), joint1..joint6 (rad).
"""
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares

ARM_JOINTS = ["arm_mount_joint", "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, a):
    x, y, z = axis
    c, s, t = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                     [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                     [t * x * z - s * y, t * y * z + s * x, t * z * z + c]])


class ArmModel:
    def __init__(self, urdf_xml, base="base_link", tip="tcp_link"):
        root = ET.fromstring(urdf_xml)
        by_child = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            ax = j.find("axis")
            axis = np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()])
            lim = j.find("limit")
            T = np.eye(4)
            T[:3, :3] = _rpy(*rpy)
            T[:3, 3] = xyz
            by_child[j.find("child").get("link")] = dict(
                name=j.get("name"), type=j.get("type"), parent=j.find("parent").get("link"), T=T,
                axis=axis / (np.linalg.norm(axis) or 1.0),
                lo=float(lim.get("lower", -math.pi)) if lim is not None else -math.pi,
                hi=float(lim.get("upper", math.pi)) if lim is not None else math.pi)
        self.by_child = by_child
        self.base = base
        self.chain = self._chain(tip)
        joints = {c["name"]: c for c in self.chain}
        self.lo = np.array([joints[n]["lo"] for n in ARM_JOINTS])
        self.hi = np.array([joints[n]["hi"] for n in ARM_JOINTS])

    def _chain(self, link):
        out = []
        while link != self.base:
            j = self.by_child[link]
            out.append(dict(j, child=link))
            link = j["parent"]
        return out[::-1]

    def fk(self, q, links=("tcp_link",)):
        """Poses (4x4, base_link frame) of the requested links for joint vector q (ARM_JOINTS order)."""
        qd = dict(zip(ARM_JOINTS, q))
        T = np.eye(4)
        out = {}
        for j in self.chain:
            T = T @ j["T"]
            if j["type"] in ("revolute", "continuous"):
                R = np.eye(4)
                R[:3, :3] = _axis_angle(j["axis"], qd.get(j["name"], 0.0))
                T = T @ R
            elif j["type"] == "prismatic":
                P = np.eye(4)
                P[:3, 3] = j["axis"] * qd.get(j["name"], 0.0)
                T = T @ P
            if j["child"] in links:
                out[j["child"]] = T.copy()
        return out

    def ik(self, lift, pos, seed, z_dir=(0, 0, -1), x_dir=None):
        """Joints (lift fixed) putting tcp_link at pos with its z axis along z_dir. Returns (q, error_m)."""
        pos, z_dir = np.asarray(pos, float), np.asarray(z_dir, float)
        lo, hi = self.lo[1:] + 1e-3, self.hi[1:] - 1e-3
        seed = np.clip(np.asarray(seed, float)[1:], lo, hi)

        def f(q6):
            T = self.fk([lift, *q6])["tcp_link"]
            r = list(T[:3, 3] - pos) + list(0.3 * (T[:3, 2] - z_dir))
            if x_dir is not None:
                r += list(0.1 * (T[:3, 0] - np.asarray(x_dir)))
            return r + list(0.003 * (q6 - seed))       # stay close to the seed -> smooth paths
        best = None
        for k, s in enumerate([seed] + [lo + (hi - lo) * np.random.default_rng(k).random(6) for k in range(4)]):
            r = least_squares(f, s, bounds=(lo, hi), max_nfev=200)
            err = float(np.linalg.norm(self.fk([lift, *r.x])["tcp_link"][:3, 3] - pos))
            if best is None or err < best[1]:
                best = (np.concatenate([[lift], r.x]), err)
            if err < 0.003:
                break
        return best
