"""Avisos para personas: log del nodo y /system/status (los muestra el monitor)."""

import json

from rclpy.node import Node
from std_msgs.msg import String

from contract import topics

NODE_NAME = "controller"


class Status:
    def __init__(self, node: Node) -> None:
        self._log = node.get_logger()
        self._publisher = node.create_publisher(String, topics.SYSTEM_STATUS, 10)

    def __call__(self, level: str, text: str) -> None:
        # rclpy exige un punto de llamada por severidad
        if level == "INFO":
            self._log.info(text)
        elif level == "WARN":
            self._log.warning(text)
        else:
            self._log.error(text)
        payload = {"node": NODE_NAME, "level": level, "text": text}
        self._publisher.publish(String(data=json.dumps(payload, ensure_ascii=False)))
