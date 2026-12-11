#!/usr/bin/env python3
"""Herramienta hacia abajo sobre la mesa (DOMINO_BASE). ./run.sh moves/go_domino_base.py"""

import rclpy

from core import poses
from core.arm import Arm


def main() -> None:
    rclpy.init()
    arm = Arm()
    if arm.move_joints(poses.DOMINO_BASE_JOINTS):
        arm.get_logger().info("At domino base")
    else:
        arm.get_logger().error("Move failed (is the pendant program in Play?)")
    arm.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
