"""Checks on config/arm_poses.yaml and the surface park poses (no ROS needed)."""
import pathlib

import numpy as np
import yaml

PKG = pathlib.Path(__file__).resolve().parent.parent
LIMITS = {  # from piper_arm.xacro / robot_core.xacro
    "arm_mount_joint": (0.0, 0.55), "joint1": (-2.618, 2.618), "joint2": (0.0, 3.14),
    "joint3": (-2.967, 0.0), "joint4": (-1.745, 1.745), "joint5": (-1.22, 1.22), "joint6": (-2.0944, 2.0944),
}


def load():
    return yaml.safe_load((PKG / "config" / "arm_poses.yaml").read_text())


def test_all_targets_within_joint_limits():
    data = load()
    assert data["joints"] == list(LIMITS)
    targets = list(data["poses"].values()) + [q for s in data["sequences"].values()
                                               for part in ("approach", "points", "retreat") for q in s[part]]
    for q in targets:
        assert len(q) == 7
        for name, v in zip(data["joints"], q):
            lo, hi = LIMITS[name]
            assert lo - 1e-3 <= v <= hi + 1e-3, (name, v)


def test_wipe_sequences_are_smooth():
    for name, seq in load()["sequences"].items():
        pts = np.array(seq["approach"] + seq["points"] + seq["retreat"])
        assert len(seq["points"]) >= 10, name
        assert np.allclose(pts[:, 0], pts[0, 0]), "lift stays put while wiping"
        strokes = np.array(seq["points"])
        assert np.abs(np.diff(strokes[:, 1:], axis=0)).max() < 0.6, name
