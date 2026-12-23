#!/usr/bin/env python3
"""Paints the floor the cleaning head has passed over and reports progress.

in : /map, /cleaning/active (Bool), /cleaning/dirt (Int32MultiArray [removed, total]), TF map->base_link
out: /cleaning/covered  (OccupancyGrid, cleaned cells = 99 -> cyan with RViz's "costmap" colour scheme)
     /cleaning/coverage (Float32, percent of the cleanable floor)
     /cleaning/status   (Marker, text floating above the robot)
"""
import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, ColorRGBA, Float32, Int32MultiArray
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from .coverage import cleanable_area, paint_footprint, reachable_centres

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class CoverageTracker(Node):
    def __init__(self):
        super().__init__("coverage_tracker")
        self.declare_parameter("head_x_min", 0.0)        # cleaning head under the front half of the chassis
        self.declare_parameter("head_x_max", 0.35)
        self.declare_parameter("head_half_width", 0.25)
        self.declare_parameter("robot_radius", 0.45)      # floor counted as cleanable (wall-following distance)
        self.declare_parameter("paint_value", 99)
        g = self.get_parameter
        self.hx0, self.hx1, self.hw = g("head_x_min").value, g("head_x_max").value, g("head_half_width").value
        self.map = None
        self.covered = None
        self.cleanable = None
        self.last_cleanable = 0.0
        self.active = False
        self.dirt = (0, 0)
        self.last_pose = None
        self.distance = 0.0
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_subscription(OccupancyGrid, "/map", self.map_cb, LATCHED)
        self.create_subscription(Bool, "/cleaning/active", lambda m: setattr(self, "active", m.data), LATCHED)
        self.create_subscription(Int32MultiArray, "/cleaning/dirt", self.dirt_cb, 10)
        self.pub_grid = self.create_publisher(OccupancyGrid, "/cleaning/covered", LATCHED)
        self.pub_pct = self.create_publisher(Float32, "/cleaning/coverage", 10)
        self.pub_status = self.create_publisher(Marker, "/cleaning/status", 10)
        self.create_timer(0.1, self.paint)
        self.create_timer(0.5, self.publish)

    def map_cb(self, m):
        """The SLAM map grows while the robot explores: keep what was painted when its size or origin
        changes, and recompute the cleanable floor at most every few seconds."""
        old, old_cov = self.map, self.covered
        self.map = m
        res = m.info.resolution
        org = (m.info.origin.position.x, m.info.origin.position.y)
        same = old is not None and (m.info.width, m.info.height) == (old.info.width, old.info.height) and \
            abs(old.info.origin.position.x - org[0]) < 1e-6 and abs(old.info.origin.position.y - org[1]) < 1e-6
        if not same:
            cov = np.zeros((m.info.height, m.info.width), bool)
            if old_cov is not None:
                dc = int(round((old.info.origin.position.x - org[0]) / res))
                dr = int(round((old.info.origin.position.y - org[1]) / res))
                h, w = old_cov.shape
                r0, c0 = max(0, dr), max(0, dc)
                r1, c1 = min(cov.shape[0], dr + h), min(cov.shape[1], dc + w)
                if r1 > r0 and c1 > c0:
                    cov[r0:r1, c0:c1] = old_cov[r0 - dr:r1 - dr, c0 - dc:c1 - dc]
            self.covered = cov
        now = self.get_clock().now().nanoseconds * 1e-9
        if same and self.cleanable is not None and now - self.last_cleanable < 5.0:
            return
        self.last_cleanable = now
        grid = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        seed = self.last_pose[:2] if self.last_pose is not None else None
        reach = reachable_centres(grid, res, self.get_parameter("robot_radius").value, seed_xy=seed, origin_xy=org)
        self.cleanable = cleanable_area(reach, res, self.hw)

    def dirt_cb(self, m):
        if len(m.data) >= 2:
            self.dirt = (m.data[0], m.data[1])

    def pose(self):
        try:
            t = self.tf.lookup_transform("map", "base_link", Time(), timeout=Duration(seconds=0.05))
        except Exception:  # noqa: BLE001
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def paint(self):
        p = self.pose()
        if p is None or self.map is None:
            return
        if self.last_pose is not None:
            self.distance += math.dist(p[:2], self.last_pose[:2])
        if self.active:
            m = self.map
            org = (m.info.origin.position.x, m.info.origin.position.y)
            # interpolate between poses so fast motion leaves no gaps
            steps = 1 if self.last_pose is None else max(1, int(math.dist(p[:2], self.last_pose[:2]) / 0.05))
            for i in range(1, steps + 1):
                if self.last_pose is None:
                    q = p
                else:
                    t = i / steps
                    q = (self.last_pose[0] + (p[0] - self.last_pose[0]) * t,
                         self.last_pose[1] + (p[1] - self.last_pose[1]) * t, p[2])
                paint_footprint(self.covered, m.info.resolution, org, q, self.hx0, self.hx1, self.hw)
        self.last_pose = p

    def percent(self):
        if self.cleanable is None or not self.cleanable.any():
            return 0.0
        return 100.0 * float((self.covered & self.cleanable).sum()) / float(self.cleanable.sum())

    def publish(self):
        if self.map is None:
            return
        g = OccupancyGrid()
        g.header.frame_id = "map"
        g.header.stamp = self.get_clock().now().to_msg()
        g.info = self.map.info
        g.data = np.where(self.covered, int(self.get_parameter("paint_value").value), 0).astype(np.int8).ravel().tolist()
        self.pub_grid.publish(g)
        pct = self.percent()
        self.pub_pct.publish(Float32(data=pct))
        p = self.last_pose
        if p is None:
            return
        txt = Marker(type=Marker.TEXT_VIEW_FACING, ns="status", id=0, action=Marker.ADD)
        txt.header.frame_id = "map"
        txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = p[0], p[1], 1.5
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.28
        txt.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        removed, total = self.dirt
        state = "CLEANING" if self.active else "IDLE"
        txt.text = f"{state}  |  floor {pct:4.1f}%  |  dirt {removed}/{total}  |  {self.distance:4.1f} m"
        self.pub_status.publish(txt)


def main():
    rclpy.init()
    rclpy.spin(CoverageTracker())


if __name__ == "__main__":
    main()
