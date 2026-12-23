#!/usr/bin/env python3
"""Makes the dirt patches in the Gazebo world disappear when the robot cleans over them.

The patches are static visual-only models named dirt_0 ... dirt_N in the world file
(positions in config/dirt_spots.yaml, written by tools/gen_showcase_world.py).
While /cleaning/active is true, any patch under the cleaning head is removed from
Gazebo with the world's /remove service (via the `ign service` CLI) and from RViz.

out: /cleaning/dirt (Int32MultiArray [removed, total]), /cleaning/dirt_markers (MarkerArray)
"""
import math
import shutil
import subprocess
import threading

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, ColorRGBA, Int32MultiArray
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .coverage import point_under_head

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class DirtManager(Node):
    def __init__(self):
        super().__init__("dirt_manager")
        self.declare_parameter("dirt_x", [0.0])
        self.declare_parameter("dirt_y", [0.0])
        self.declare_parameter("dirt_r", [0.1])
        self.declare_parameter("world_name", "default")
        self.declare_parameter("head_x_min", 0.0)
        self.declare_parameter("head_x_max", 0.35)
        self.declare_parameter("head_half_width", 0.25)
        g = self.get_parameter
        xs, ys, rs = g("dirt_x").value, g("dirt_y").value, g("dirt_r").value
        self.spots = [(i, x, y, r) for i, (x, y, r) in enumerate(zip(xs, ys, rs))]
        self.removed = set()
        self.world = g("world_name").value
        self.head = (g("head_x_min").value, g("head_x_max").value, g("head_half_width").value)
        self.cli = shutil.which("ign") or shutil.which("gz")
        if self.cli is None:
            self.get_logger().warn("no `ign`/`gz` CLI found: dirt is removed in RViz only")
        self.active = False
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_subscription(Bool, "/cleaning/active", lambda m: setattr(self, "active", m.data), LATCHED)
        self.pub_count = self.create_publisher(Int32MultiArray, "/cleaning/dirt", 10)
        self.pub_mk = self.create_publisher(MarkerArray, "/cleaning/dirt_markers", LATCHED)
        self.create_timer(0.1, self.check)
        self.create_timer(1.0, self.publish)
        self.publish_markers()
        self.get_logger().info(f"{len(self.spots)} dirt patches loaded")

    def pose(self):
        try:
            t = self.tf.lookup_transform("map", "base_link", Time(), timeout=Duration(seconds=0.05))
        except Exception:  # noqa: BLE001
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def check(self):
        if not self.active:
            return
        p = self.pose()
        if p is None:
            return
        hit = [s for s in self.spots if s[0] not in self.removed
               and point_under_head(s[1], s[2], p, *self.head, margin=s[3] * 0.5)]
        for i, *_ in hit:
            self.removed.add(i)
            threading.Thread(target=self.remove_in_gazebo, args=(i,), daemon=True).start()
        if hit:
            self.publish_markers()
            self.publish()

    def remove_in_gazebo(self, i):
        if self.cli is None:
            return
        gz = self.cli.endswith("gz")
        msgs = "gz.msgs" if gz else "ignition.msgs"
        cmd = [self.cli, "service", "-s", f"/world/{self.world}/remove",
               "--reqtype", f"{msgs}.Entity", "--reptype", f"{msgs}.Boolean",
               "--timeout", "2000", "--req", f'name: "dirt_{i}" type: MODEL']
        try:
            subprocess.run(cmd, check=False, capture_output=True, timeout=5)
        except (OSError, subprocess.SubprocessError) as e:
            self.get_logger().warn(f"could not remove dirt_{i}: {e}")

    def publish(self):
        self.pub_count.publish(Int32MultiArray(data=[len(self.removed), len(self.spots)]))

    def publish_markers(self):
        ma = MarkerArray()
        for i, x, y, r in self.spots:
            m = Marker(type=Marker.CYLINDER, ns="dirt", id=i)
            m.header.frame_id = "map"
            if i in self.removed:
                m.action = Marker.DELETE
            else:
                m.action = Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 0.01
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = 2 * r
                m.scale.z = 0.01
                m.color = ColorRGBA(r=0.45, g=0.30, b=0.15, a=0.95)
            ma.markers.append(m)
        self.pub_mk.publish(ma)


def main():
    rclpy.init()
    rclpy.spin(DirtManager())


if __name__ == "__main__":
    main()
