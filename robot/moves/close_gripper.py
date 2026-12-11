#!/usr/bin/env python3
"""Cierra la pinza con la fuerza de agarre. ./run.sh moves/close_gripper.py"""

import rclpy

from core.gripper import CLOSE_MM, Gripper


def main() -> None:
    rclpy.init()
    gripper = Gripper()
    if gripper.move(CLOSE_MM):
        gripper.get_logger().info("Gripper closed")
    gripper.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
