#!/usr/bin/env python3
"""Run one arm move on its own, without driving (robot stays where it is).

    ros2 run cleaning_robot_showcase arm_demo --ros-args -p use_sim_time:=true -p move:=hello
    move: hello | stow | island_wipe | ottoman_wipe | all
Wipe moves (island_wipe, ottoman_wipe) are fixed demo motions for the showcase apartment;
anywhere else they are a dry run in the air.
"""
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from .arm_show import ArmShow


def main():
    rclpy.init()
    node = Node("arm_demo")
    node.declare_parameter("move", "hello")
    node.declare_parameter("arm_poses", os.path.join(get_package_share_directory("cleaning_robot_showcase"),
                                                     "config", "arm_poses.yaml"))
    arm = ArmShow(node, node.get_parameter("arm_poses").value)
    move = node.get_parameter("move").value
    moves = ["hello", "island_wipe", "ottoman_wipe"] if move == "all" else [move]
    arm.stow()
    for m in moves:
        node.get_logger().info(f"arm: {m}")
        if m == "hello":
            arm.hello()
        elif m == "stow":
            arm.stow()
        else:
            arm.wipe(m)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
