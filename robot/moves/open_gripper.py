#!/usr/bin/env python3
"""Abre la pinza. ./run.sh moves/open_gripper.py [mm]"""

import argparse

import rclpy

from core.gripper import OPEN_MM, Gripper


def main() -> None:
    parser = argparse.ArgumentParser(description="Open the RG2 gripper")
    parser.add_argument("width_mm", type=float, nargs="?", default=OPEN_MM, help=f"default {OPEN_MM:.0f}")
    args = parser.parse_args()
    rclpy.init()
    gripper = Gripper()
    if gripper.move(args.width_mm):
        gripper.get_logger().info(f"Gripper at {args.width_mm:.0f} mm")
    gripper.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
