"""Pide un número al nodo de visión de fichas y espera su respuesta."""

import json
import queue
import time

from rclpy.node import Node
from std_msgs.msg import Int8, String

from contract import topics

REPLY_TIMEOUT_S = 10.0
DISCOVERY_WAIT_S = 3.0


class VisionClient:
    def __init__(self, node: Node) -> None:
        self._node = node
        self._replies: queue.Queue = queue.Queue()
        node.create_subscription(String, topics.DOMINO_REPORT, lambda m: self._replies.put(m.data), 10)
        self._publisher = node.create_publisher(Int8, topics.DOMINO_REQUEST, 10)

    def ask(self, number: int) -> dict:
        while not self._replies.empty():  # descarta respuestas viejas
            self._replies.get_nowait()
        deadline = time.monotonic() + DISCOVERY_WAIT_S
        while self._publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.05)
        if self._publisher.get_subscription_count() == 0:
            self._node.get_logger().warning(
                f"Nobody listens on {topics.DOMINO_REQUEST} (is the tile vision node running?)")
        self._publisher.publish(Int8(data=number))

        deadline = time.monotonic() + REPLY_TIMEOUT_S
        while time.monotonic() < deadline:
            try:
                answer = json.loads(self._replies.get(timeout=deadline - time.monotonic()))
            except queue.Empty:
                break
            if answer.get("number") == number:
                return answer
        raise TimeoutError(f"Tile vision did not answer within {REPLY_TIMEOUT_S:.0f} s")
