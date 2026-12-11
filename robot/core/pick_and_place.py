"""Un turno: home → visión → recoger → colocar → home.

Respuesta de visión (contract/topics.md): x, y en m en "world"; yaw en rad = dirección de la
mitad con el número, ahora (pick) y una vez colocada (place). z no viene: la mesa es plana.
"""

import json
import math
import time

from core import poses
from core.gripper import CLOSE_MM, OPEN_MM
from core.robot import Robot

SIDE_TEXT = {"left": "on the left", "right": "on the right", "center": "in the center"}
HARD_ERRORS = ("ArUco", "camera", "Invalid", "Frame")  # problemas de montaje, no de juego


def wrap(angle: float) -> float:
    """Ángulo en [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def tool_down_quaternion(psi: float) -> tuple[float, float, float, float]:
    """q = Rz(psi)·Rx(pi): tool0 hacia abajo; los dedos cierran a lo largo de x de tool0."""
    return (math.cos(psi / 2), math.sin(psi / 2), 0.0, 0.0)


def wrist_angles(pick_yaw: float, place_yaw: float | None,
                 grasp: str = "across") -> tuple[float, float | None]:
    """(psi al recoger, psi al colocar).

    across: dedos en los lados largos (psi = yaw + 90°); along: en los extremos (psi = yaw).
    La pinza es simétrica: psi se lleva a [-90°, 90°) para no girar la muñeca de más.
    Al colocar la muñeca gira lo mismo que debe girar la ficha, por el camino corto.
    """
    psi = pick_yaw + (math.pi / 2 if grasp == "across" else 0.0) + poses.YAW_OFFSET_RAD
    psi = (psi + math.pi / 2) % math.pi - math.pi / 2
    if place_yaw is None:
        return psi, None
    return psi, psi + wrap(place_yaw - pick_yaw)


def pick_and_place(robot: Robot, pick: dict, place: dict | None,
                   grasp_z: float, dry_run: bool) -> bool:
    """Recoge en `pick` y, si viene, coloca en `place`. True si todos los pasos salieron."""
    arm, status, log = robot.arm, robot.status, robot.arm.get_logger()
    pick = {**pick, "x": pick["x"] + poses.OFFSET_X_M, "y": pick["y"] + poses.OFFSET_Y_M}
    if place is not None:
        place = {**place, "x": place["x"] + poses.OFFSET_X_M, "y": place["y"] + poses.OFFSET_Y_M}
    for name, target in (("pick", pick), ("place", place)):
        if target is not None and math.hypot(target["x"], target["y"]) > poses.MAX_REACH_M:
            status("ERROR", f"Out of reach at {name}: ({target['x']:.3f}, {target['y']:.3f}) m")
            return False

    def gripper_to(width_mm: float):
        return lambda: robot.gripper.move(width_mm) and robot.watch.ensure_running()

    grasp = pick.get("grasp", "across")
    if grasp == "along":
        grasp_z += poses.ALONG_EXTRA_Z_M  # también al colocar: la ficha baja a la misma altura
    open_mm = float(pick.get("open_mm", OPEN_MM))
    release_mm = float(place.get("release_mm", OPEN_MM)) if place else OPEN_MM
    psi_pick, psi_place = wrist_angles(pick["yaw"], place["yaw"] if place else None, grasp)
    q_pick = tool_down_quaternion(psi_pick)
    above_pick = (pick["x"], pick["y"], grasp_z + poses.APPROACH_HEIGHT_M)
    at_pick = (pick["x"], pick["y"], grasp_z)

    # Todo alcanzable antes de mover: nunca agarrar una ficha y quedarse sin poder dejarla
    checks = [("pick", above_pick, q_pick), ("pick", at_pick, q_pick)]
    if place is not None:
        q_place = tool_down_quaternion(psi_place)
        above_place = (place["x"], place["y"], grasp_z + poses.APPROACH_HEIGHT_M)
        at_place = (place["x"], place["y"], grasp_z + poses.PLACE_EXTRA_Z_M)
        checks += [("place", above_place, q_place), ("place", at_place, q_place)]
    for name, position, q in checks:
        if not arm.can_reach(position, q, seed=poses.DOMINO_BASE_JOINTS):
            status("ERROR", f"Out of reach at {name}: ({position[0]:.3f}, {position[1]:.3f}, "
                            f"{position[2]:.3f}) m (MoveIt finds no configuration)")
            return False

    steps = [
        ("domino base", lambda: arm.move_joints(poses.DOMINO_BASE_JOINTS)),
        (f"open gripper to {open_mm:.0f} mm ({grasp})", gripper_to(open_mm)),
        (f"above tile {above_pick}", lambda: arm.move_pose(above_pick, q_pick)),
        (f"descend to {at_pick}", lambda: arm.move_pose(at_pick, q_pick)),
        ("close gripper", gripper_to(CLOSE_MM)),
        (f"lift to {above_pick}", lambda: arm.move_pose(above_pick, q_pick)),
    ]
    log.info(f"Pick at {pick}, wrist {math.degrees(psi_pick):.1f} deg")
    if place is not None:
        steps += [
            (f"above place {above_place}", lambda: arm.move_pose(above_place, q_place)),
            (f"descend to {at_place}", lambda: arm.move_pose(at_place, q_place)),
            (f"open gripper to {release_mm:.0f} mm (release)", gripper_to(release_mm)),
            (f"lift to {above_place}", lambda: arm.move_pose(above_place, q_place)),
        ]
        log.info(f"Place at {place}, wrist {math.degrees(psi_place):.1f} deg "
                 f"(turn {math.degrees(psi_place - psi_pick):.1f} deg)")
    steps.append(("domino base", lambda: arm.move_joints(poses.DOMINO_BASE_JOINTS)))

    for name, step in steps:
        if robot.stop.is_set():
            status("WARN", f"STOP: halted before '{name}'")
            return False
        log.info(f"-> {name}")
        if dry_run or step():
            continue
        # Causas típicas: el pendant se detuvo tarde tras la pinza, u OMPL no halló plan a tiempo
        if "gripper" not in name:
            log.warning(f"'{name}' failed, retrying once")
            time.sleep(1.0)
            if robot.watch.ensure_running() and step():
                continue
        status("ERROR", f"Arm failure: {name}")
        return False
    return True


def play_turn(robot: Robot, number: int | None, answer: dict | None = None,
              grasp_z: float = poses.GRASP_Z_M, dry_run: bool = False) -> None:
    """Sin `answer` pide `number` a visión; con `answer` usa esa respuesta."""
    arm, status = robot.arm, robot.status
    if answer is None:
        if not dry_run and not arm.move_joints(poses.HOME_JOINTS):
            status("ERROR", "Could not go home (is the pendant program in Play?)")
            return
        answer = robot.vision.ask(number)
        arm.get_logger().info(f"Vision: {json.dumps(answer)}")

    if not answer.get("found"):
        message = answer.get("message") or "Tile vision found nothing to move"
        status("ERROR" if any(w in message for w in HARD_ERRORS) else "WARN", message)
        return
    place = answer.get("place")
    try:
        if pick_and_place(robot, answer["pick"], place, grasp_z, dry_run):
            a, b = answer.get("tile") or ["?", "?"]
            if place:
                side = SIDE_TEXT.get(answer.get("side"), answer.get("side"))
                status("INFO", f"Tile {a}|{b} placed {side}")
            else:
                status("INFO", f"Tile {a}|{b} picked")
    finally:
        if not dry_run:
            arm.move_joints(poses.HOME_JOINTS)
