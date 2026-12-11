"""Vigila el programa External Control del pendant y lo reanuda.

Un comando a la pinza (XML-RPC al URCap de OnRobot) a veces lo detiene; entonces el
controlador de trayectorias rechaza todo ("Controller is not running").
"""

import threading
import time

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from core.status import Status

PROGRAM_RUNNING_TOPIC = "/io_and_status_controller/robot_program_running"
PLAY_SERVICE = "/dashboard_client/play"
PLAY_WAIT_S = 120.0  # espera a que alguien pulse Play


class ProgramWatch:
    def __init__(self, node: Node, status: Status, stop: threading.Event) -> None:
        self._status = status
        self._stop = stop
        self.running: bool | None = None  # None: el driver aún no lo ha publicado
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Bool, PROGRAM_RUNNING_TOPIC, self._on_state, latched)
        self._play = node.create_client(Trigger, PLAY_SERVICE)

    def _on_state(self, msg: Bool) -> None:
        self.running = msg.data

    def ensure_running(self) -> bool:
        """Intenta Play por el dashboard y si no, espera a una persona."""
        time.sleep(0.5)  # el driver tarda en reportar la parada
        if self.running is not False:
            return True
        self._status("ERROR", "Pendant program stopped: press Play to continue")
        if self._play.wait_for_service(timeout_sec=1.0):
            future = self._play.call_async(Trigger.Request())
            deadline = time.monotonic() + 5.0
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
        deadline = time.monotonic() + PLAY_WAIT_S
        while not self.running and time.monotonic() < deadline and not self._stop.is_set():
            time.sleep(0.1)
        if self.running:
            self._status("INFO", "Pendant program running again")
            time.sleep(1.0)  # el driver reconecta el controlador de trayectorias
        return bool(self.running)
