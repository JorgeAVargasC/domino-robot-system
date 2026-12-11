"""Todo lo que usa un turno: brazo, pinza, avisos, vigilancia del pendant y visión."""

import threading

import rclpy

from core.arm import Arm
from core.gripper import Gripper
from core.program_watch import ProgramWatch
from core.status import Status
from core.vision_client import VisionClient


class Robot:
    """Usar con `with Robot() as robot:` (inicia y cierra rclpy)."""

    def __enter__(self) -> "Robot":
        rclpy.init()
        self.arm = Arm()
        self.gripper = Gripper()
        self.status = Status(self.arm)
        self.stop = threading.Event()  # STOP: se revisa entre pasos
        self.watch = ProgramWatch(self.arm, self.status, self.stop)
        self.vision = VisionClient(self.arm)
        return self

    def __exit__(self, *exc) -> None:
        self.gripper.destroy_node()
        self.arm.destroy_node()
        rclpy.try_shutdown()
