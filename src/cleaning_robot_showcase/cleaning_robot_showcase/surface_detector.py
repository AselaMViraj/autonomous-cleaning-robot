#!/usr/bin/env python3
"""Finds tables and other flat surfaces with the ZED depth camera while the robot drives around.

in : /zed/points (PointCloud2), TF map <- camera, base_link <- camera
out: /cleaning/surfaces (String, latched): JSON list of {center, size, yaw, height, area, seat, objects}
     /cleaning/surface_markers (MarkerArray): the surfaces in RViz (teal = to wipe, grey = seat/skipped)
"""
import json

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .surfaces import SurfaceGrid, find_surfaces, near_segments, rect_corners

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
# optical frame (z forward, x right, y down) -> body frame (x forward, y left, z up)
OPTICAL_TO_BODY = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)


def transform_matrix(t):
    q = t.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    tr = t.transform.translation
    return R, np.array([tr.x, tr.y, tr.z])


def cloud_xyz(msg, max_points):
    """x, y, z of a PointCloud2 as an (N, 3) float array (NaNs dropped, decimated to max_points)."""
    off = {f.name: f.offset for f in msg.fields}
    if not all(k in off for k in "xyz"):
        return np.zeros((0, 3))
    n = msg.width * msg.height
    step = max(1, n // max_points)
    # a different offset every frame: while the robot stands still, successive frames then keep
    # different pixels and add up to the full image (a fixed stride kept the same pixels every time)
    start = int(np.random.randint(step)) if step > 1 else 0
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(n, msg.point_step)[start::step]
    pts = np.stack([raw[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in "xyz"], 1).astype(float)
    return pts[np.isfinite(pts).all(axis=1)]


class SurfaceDetector(Node):
    def __init__(self):
        super().__init__("surface_detector")
        self.declare_parameter("cloud_topic", "/zed/points")
        self.declare_parameter("max_points", 30000)
        self.declare_parameter("min_height", 0.38)
        self.declare_parameter("max_height", 1.12)
        self.declare_parameter("point_convention", "auto")     # auto | body | optical
        # own body (base, enclosure, tower) as a box in base_link; the arm is removed separately along
        # its links (it reaches out over tables, so a fixed box in front either missed it or, at 0.8 m,
        # also threw away the near half of low furniture the camera was looking at)
        self.declare_parameter("robot_box", [-0.40, 0.65, 0.42])  # x_min, x_max, half width
        self.declare_parameter("arm_links", ["arm_base_link", "link1", "link2", "link3", "link4", "link5",
                                             "link6", "gripper_base", "tcp_link", "sponge_link"])
        self.declare_parameter("arm_radius", 0.11)
        self.grid = SurfaceGrid()
        self.convention = self.get_parameter("point_convention").value
        self.votes = {"body": 0, "optical": 0}
        self.last = 0.0
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_subscription(PointCloud2, self.get_parameter("cloud_topic").value, self.cloud_cb,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(String, "/cleaning/surfaces", LATCHED)
        self.pub_m = self.create_publisher(MarkerArray, "/cleaning/surface_markers", LATCHED)
        self.create_timer(2.0, self.publish)

    def cloud_cb(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last < 0.4:               # ~2 Hz is plenty
            return
        self.last = now
        try:
            t_map = self.tf.lookup_transform("map", msg.header.frame_id, Time.from_msg(msg.header.stamp),
                                             timeout=Duration(seconds=0.2))
            t_base = self.tf.lookup_transform("base_link", msg.header.frame_id, Time.from_msg(msg.header.stamp),
                                              timeout=Duration(seconds=0.2))
        except Exception:  # noqa: BLE001
            return
        pts = cloud_xyz(msg, self.get_parameter("max_points").value)
        if len(pts) == 0:
            return
        if self.convention == "auto":
            pts = self.pick_convention(pts, t_map)
            if pts is None:
                return
        elif self.convention == "optical":
            pts = pts @ OPTICAL_TO_BODY.T
        Rb, tb = transform_matrix(t_base)
        pb = pts @ Rb.T + tb
        x0, x1, hw = self.get_parameter("robot_box").value
        keep = ~((pb[:, 0] > x0) & (pb[:, 0] < x1) & (np.abs(pb[:, 1]) < hw))
        arm = self.arm_segments(msg.header.stamp)
        if arm is None:
            return                                       # arm pose unknown: don't risk mapping it as furniture
        keep &= ~near_segments(pb, arm, self.get_parameter("arm_radius").value)
        Rm, tm = transform_matrix(t_map)
        self.grid.add((pts[keep]) @ Rm.T + tm)

    def arm_segments(self, stamp):
        """Arm as line segments between consecutive link origins, in base_link, at the cloud's time."""
        pos = []
        for link in self.get_parameter("arm_links").value:
            t = None
            for when in (Time.from_msg(stamp), Time()):  # at the cloud's time, else the latest pose
                try:
                    t = self.tf.lookup_transform("base_link", link, when, timeout=Duration(seconds=0.05))
                    break
                except Exception:  # noqa: BLE001
                    continue
            if t is None:
                return None
            tr = t.transform.translation
            pos.append((tr.x, tr.y, tr.z))
        segs = list(zip(pos[:-1], pos[1:]))
        segs.append((pos[-1], pos[-1]))                   # the sponge itself
        return segs

    def pick_convention(self, pts, t_map):
        """Gazebo and the real ZED driver use different camera frame conventions; pick the one that
        puts the most points on the floor (z = 0) and remember it."""
        Rm, tm = transform_matrix(t_map)
        for name, p in (("body", pts), ("optical", pts @ OPTICAL_TO_BODY.T)):
            z = (p @ Rm.T + tm)[:, 2]
            self.votes[name] += int((np.abs(z) < 0.03).sum())
        if sum(self.votes.values()) > 20000:
            self.convention = max(self.votes, key=self.votes.get)
            self.get_logger().info(f"camera points use the {self.convention} frame convention")
        return None if self.convention == "auto" else (pts if self.convention == "body" else pts @ OPTICAL_TO_BODY.T)

    def publish(self):
        surfaces = find_surfaces(self.grid, self.get_parameter("min_height").value,
                                 self.get_parameter("max_height").value)
        self.pub.publish(String(data=json.dumps(surfaces)))
        ma = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = "map"
        ma.markers.append(clear)
        for i, s in enumerate(surfaces):
            colour = ColorRGBA(r=0.6, g=0.6, b=0.6, a=0.5) if s["seat"] else ColorRGBA(r=0.1, g=0.8, b=0.8, a=0.9)
            outline = Marker(type=Marker.LINE_STRIP, ns="surface", id=i, action=Marker.ADD)
            outline.header.frame_id = "map"
            outline.pose.orientation.w = 1.0
            outline.scale.x = 0.025
            outline.color = colour
            c = rect_corners(s)
            outline.points = [Point(x=x, y=y, z=s["height"] + 0.01) for x, y in c + c[:1]]
            label = Marker(type=Marker.TEXT_VIEW_FACING, ns="surface_label", id=i, action=Marker.ADD)
            label.header.frame_id = "map"
            label.pose.position.x, label.pose.position.y = s["center"]
            label.pose.position.z = s["height"] + 0.15
            label.pose.orientation.w = 1.0
            label.scale.z = 0.12
            label.color = colour
            label.text = ("seat " if s["seat"] else "table ") + f"{s['height']:.2f} m"
            ma.markers += [outline, label]
        self.pub_m.publish(ma)


def main():
    rclpy.init()
    rclpy.spin(SurfaceDetector())


if __name__ == "__main__":
    main()
