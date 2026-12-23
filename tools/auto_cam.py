#!/usr/bin/env python3
"""Switch the Gazebo camera automatically from the mission's progress messages (/cleaning/state).

Run in its own terminal after starting the simulation (ROS sourced, IGN_IP set like the launch):
    python3 ~/auto_cam.py              # uses ~/cam.sh
    python3 ~/auto_cam.py /path/cam.sh
"""
import os
import subprocess
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

CAM = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser("~/cam.sh")

# first matching prefix wins: (message starts with, camera view)
RULES = [
    ("Hello", "front"),                     # arm wave at the start
    ("Mapping the area", "top"),            # whole apartment while the map builds
    ("Checking for unexplored", "top"),
    ("Looking at furniture", "high"),       # driving round to look at furniture
    ("Map frozen", "high"),
    ("Table at", "high"),                   # a table finished: driving to the next one
    ("Table ", "side"),                     # "Table 1.85 x 1.10 m ...: n parking spots" -> wiping starts
    ("Floor:", "high"),                     # floor lanes and wall passes
    ("Returning to the start", "high"),
    ("Cleaning run complete", "top"),
]


class AutoCam(Node):
    def __init__(self):
        super().__init__("auto_cam")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/cleaning/state", self.on_state, qos)
        self.view = None
        self.get_logger().info(f"switching the Gazebo camera with {CAM}")

    def on_state(self, msg):
        for prefix, view in RULES:
            if msg.data.startswith(prefix):
                if view != self.view:
                    self.view = view
                    self.get_logger().info(f"{msg.data[:60]!r} -> {view}")
                    subprocess.Popen([CAM, view], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return


def main():
    rclpy.init()
    node = AutoCam()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
