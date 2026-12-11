#!/usr/bin/env python3
"""Pose actual de tool0 en "world": para medir GRASP_Z_M, offsets y ArUco. ./run.sh moves/where.py"""

import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from core.arm import TOOL_LINK, WORLD_FRAME


def main() -> None:
    rclpy.init()
    node = Node("where")
    buffer = Buffer()
    TransformListener(buffer, node, spin_thread=True)
    tf = buffer.lookup_transform(WORLD_FRAME, TOOL_LINK, Time(), timeout=Duration(seconds=3.0))
    p, q = tf.transform.translation, tf.transform.rotation
    psi = 2 * math.atan2(q.y, q.x)  # válido con la herramienta hacia abajo
    print(f"{TOOL_LINK}: x={p.x:.4f} y={p.y:.4f} z={p.z:.4f} m  |  yaw (tool down) = "
          f"{math.degrees(psi):.1f} deg  |  quaternion x={q.x:.3f} y={q.y:.3f} z={q.z:.3f} w={q.w:.3f}")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
