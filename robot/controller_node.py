#!/usr/bin/env python3
"""Nodo controlador del juego: único que mueve el robot.

    /gesture/command (String "0".."6" | "STOP") ──► turno completo (core/pick_and_place.py)
    /robot/state     (String READY | BUSY, cada 1 s) ◄──
    /system/status   (String JSON) ◄── avisos para el monitor

    ./run.sh controller_node.py
    ./run.sh controller_node.py --dry-run     # sin mover: solo imprime las poses
"""

import argparse
import queue

from std_msgs.msg import String

from contract import topics
from core import poses
from core.pick_and_place import play_turn
from core.robot import Robot

NUMBERS = {str(n) for n in range(7)}


def main() -> None:
    parser = argparse.ArgumentParser(description="Domino game controller")
    parser.add_argument("--dry-run", action="store_true", help="print the poses, do not move")
    args = parser.parse_args()

    with Robot() as robot:
        commands: queue.Queue = queue.Queue()
        state = {"value": "READY"}
        state_publisher = robot.arm.create_publisher(String, topics.ROBOT_STATE, 10)

        def publish_state() -> None:
            state_publisher.publish(String(data=state["value"]))

        def on_command(msg: String) -> None:
            value = msg.data.strip().upper()
            if value == "STOP":
                if state["value"] == "BUSY":
                    robot.stop.set()
                robot.status("INFO", "STOP received: finishing the current move and going home")
            elif value in NUMBERS:
                if state["value"] == "READY":
                    state["value"] = "BUSY"  # aquí mismo, para ignorar un segundo clic
                    commands.put(int(value))
                else:
                    robot.arm.get_logger().info(f"Number {value} ignored: busy")
            else:
                robot.status("WARN", f"Unknown command: {value[:20]!r}")

        robot.arm.create_subscription(String, topics.GESTURE_COMMAND, on_command, 10)
        robot.arm.create_timer(1.0, publish_state)
        if not args.dry_run:
            robot.arm.move_joints(poses.HOME_JOINTS)
        robot.status("INFO", "Node ready")
        try:
            while True:
                number = commands.get()
                publish_state()
                robot.stop.clear()
                try:
                    play_turn(robot, number, dry_run=args.dry_run)
                except (TimeoutError, KeyError, ValueError) as e:
                    robot.status("ERROR", str(e))
                finally:
                    state["value"] = "READY"
                    publish_state()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
