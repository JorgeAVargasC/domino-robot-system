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

MAX_DESCEND_TRAVEL_RAD = 0.6  # bajar o subir 3 cm mueve poco las articulaciones; más = otra rama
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
    Al colocar la muñeca gira lo mismo que debe girar la ficha, por el camino corto.
    La pinza es simétrica: psi + 180° es el mismo agarre (lo elige choose_wrist).
    """
    psi = pick_yaw + (math.pi / 2 if grasp == "across" else 0.0) + poses.YAW_OFFSET_RAD
    psi = (psi + math.pi / 2) % math.pi - math.pi / 2
    if place_yaw is None:
        return psi, None
    return psi, psi + wrap(place_yaw - pick_yaw)


def _joint_travel(configs: list[list[float]]) -> float:
    return sum(sum(abs(b - a) for a, b in zip(q0, q1)) for q0, q1 in zip(configs, configs[1:]))


class JointPlan(list):
    """Articulaciones por pose, más el giro extra de muñeca elegido (0 o pi)."""

    def __init__(self, configs: list[list[float]], flip: float) -> None:
        super().__init__(configs)
        self.flip = flip


def plan_joints(arm, targets: list[tuple[float, float, float, float]]) -> "JointPlan | None":
    """Articulaciones para cada (x, y, z, psi), encadenando la semilla desde DOMINO_BASE.

    La pinza es simétrica: prueba psi y psi + 180° (mismo agarre) y se queda con la opción
    que menos mueve el brazo. None si ninguna llega a todas las poses.
    """
    best = None
    for flip in (0.0, math.pi):
        configs = [poses.DOMINO_BASE_JOINTS]
        for x, y, z, psi in targets:
            q = arm.ik((x, y, z), tool_down_quaternion(psi + flip), seed=configs[-1])
            if q is None:
                break
            configs.append(q)
        else:
            cost = _joint_travel(configs)
            for i, (_, _, z, _) in enumerate(targets):
                # bajar 3 cm mueve poco las articulaciones; mucho = KDL saltó a otra rama
                if z < targets[0][2] and _joint_travel(configs[i:i + 2]) > MAX_DESCEND_TRAVEL_RAD:
                    cost += 100.0
            if best is None or cost < best[0]:
                best = (cost, configs[1:], flip)
    if best is None:
        return None
    arm.get_logger().info(f"Wrist flip {math.degrees(best[2]):.0f} deg, joint travel {best[0]:.2f} rad")
    return JointPlan(best[1], best[2])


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
    above_pick = (pick["x"], pick["y"], grasp_z + poses.APPROACH_HEIGHT_M)
    at_pick = (pick["x"], pick["y"], grasp_z)
    targets = [(*above_pick, psi_pick), (*at_pick, psi_pick)]
    if place is not None:
        above_place = (place["x"], place["y"], grasp_z + poses.APPROACH_HEIGHT_M)
        at_place = (place["x"], place["y"], grasp_z + poses.PLACE_EXTRA_Z_M)
        targets += [(*above_place, psi_place), (*at_place, psi_place)]

    # Todas las poses antes de mover (nunca agarrar y quedarse sin poder dejarla); se mueve a
    # estas articulaciones para que MoveIt no elija otra rama de la muñeca
    joints = plan_joints(arm, targets)
    if joints is None:
        where = f"pick ({pick['x']:.3f}, {pick['y']:.3f})"
        if place is not None:
            where += f" or place ({place['x']:.3f}, {place['y']:.3f})"
        status("ERROR", f"Out of reach at {where} m (MoveIt finds no configuration)")
        return False

    flip = joints.flip
    q_pick = tool_down_quaternion(psi_pick + flip)
    q_place = tool_down_quaternion(psi_place + flip) if place is not None else None

    def to(target_joints, position, q):
        """A las articulaciones elegidas; si MoveIt no puede, a la pose (él elige la rama)."""
        def move() -> bool:
            if arm.move_joints(target_joints):
                return True
            log.warning(f"Joint goal failed, trying the pose {position}")
            return arm.move_pose(position, q)
        return move

    steps = [
        ("domino base", lambda: arm.move_joints(poses.DOMINO_BASE_JOINTS)),
        (f"open gripper to {open_mm:.0f} mm ({grasp})", gripper_to(open_mm)),
        (f"above tile {above_pick}", to(joints[0], above_pick, q_pick)),
        (f"descend to {at_pick}", to(joints[1], at_pick, q_pick)),
        ("close gripper", gripper_to(CLOSE_MM)),
        (f"lift to {above_pick}", to(joints[0], above_pick, q_pick)),
    ]
    log.info(f"Pick at {pick}, wrist {math.degrees(psi_pick):.1f} deg")
    if place is not None:
        steps += [
            (f"above place {above_place}", to(joints[2], above_place, q_place)),
            (f"descend to {at_place}", to(joints[3], at_place, q_place)),
            (f"open gripper to {release_mm:.0f} mm (release)", gripper_to(release_mm)),
            (f"lift to {above_place}", to(joints[2], above_place, q_place)),
        ]
        log.info(f"Place at {place}, wrist turn {math.degrees(psi_place - psi_pick):.1f} deg")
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
