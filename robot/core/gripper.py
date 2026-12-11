"""Pinza OnRobot RG2 por la acción GripperCommand de rg2_driver."""

import time

import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.node import Node

ACTION_NAME = "/rg2_action_server"
OPEN_MM = 100.0   # máximo de la RG2
CLOSE_MM = 15.0   # menor que la ficha: el límite de fuerza detiene los dedos
FORCE_N = 10.0    # rango RG2: 3-40 N
MOVE_TIME_S = 2.0  # el driver no confirma el fin del movimiento


class Gripper(Node):
    def __init__(self) -> None:
        super().__init__("gripper")
        self._client = ActionClient(self, GripperCommand, ACTION_NAME)

    def move(self, width_mm: float, force_n: float = FORCE_N) -> bool:
        """Lleva los dedos a width_mm y espera MOVE_TIME_S."""
        if not self._client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(f"Action server {ACTION_NAME} not available (is the gripper driver running?)")
            return False

        goal = GripperCommand.Goal()
        goal.command.position = float(width_mm)
        goal.command.max_effort = float(force_n)

        send_future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("Gripper goal rejected")
            return False

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        # La lectura de ancho no funciona en este robot (siempre 0 mm): reached_goal no es fiable
        result_future.result()
        time.sleep(MOVE_TIME_S)
        return True
