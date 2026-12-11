#!/usr/bin/env python3
"""Brazo de pie (HOME). ./run.sh moves/go_home.py"""

import rclpy

from core import poses
from core.arm import Arm


def main() -> None:
    rclpy.init()
    arm = Arm()
    if arm.move_joints(poses.HOME_JOINTS):
        arm.get_logger().info("At home")
    else:
        arm.get_logger().error("Move failed (is the pendant program in Play?)")
    arm.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
