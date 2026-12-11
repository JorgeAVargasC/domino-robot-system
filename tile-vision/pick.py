"""find_pick(frame, n): qué ficha del pool agarrar para el número n y dónde dejarla.

Sin cámara ni ROS:
    python tile-vision/pick.py --image tile-vision/assets/lab-2026-12-10.jpg --number 2 [--debug out.png]
"""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

import config
import geometry
import gripper
import tiles

BOUNDARY_Y = config.GAME_ZONE_ROBOT_MM[1]  # límite pool | juego (y robot, mm)
_gx0, _gy0, _gx1, _gy1 = config.GAME_ZONE_ROBOT_MM
_px0, _py0, _px1, _py1 = config.POOL_ZONE_ROBOT_MM
GAME_VIEW = (_gx0, _gy0 - config.ZONE_OVERLAP_MM, _gx1, _gy1)
POOL_VIEW = (_px0, _py0, _px1, _py1 + config.ZONE_OVERLAP_MM)


def _robot_y(tile, view, zone) -> float:
    return geometry.table_to_robot(geometry.zone_px_to_table(tile.center_px, view, zone))[1]



def _answer(n: int, message: str | None, **fields) -> dict:
    base = {"number": n, "found": False, "tile": None, "side": None, "pick": None,
            "place": None, "aruco_error_mm": None, "message": message}
    base.update(fields)
    return base


def _robot_pose(center_table, direction_table) -> dict:
    """Punto y dirección de mesa → {"x", "y" (m), "yaw" (rad)} en el marco robot."""
    x, y = geometry.table_to_robot(center_table)
    yaw = geometry.table_angle_to_robot(math.atan2(direction_table[1], direction_table[0]))
    return {"x": round(x / 1000, 4), "y": round(y / 1000, 4), "yaw": round(yaw, 4)}


def _reachable(distance_mm: float) -> bool:
    return config.REACH_MIN_MM <= distance_mm <= config.REACH_MAX_MM


def _place_next_to(end: np.ndarray, outward: np.ndarray, min_gap_mm: float) -> np.ndarray:
    """Centro de la ficha nueva junto a `end` (mm de mesa), hacia `outward`."""
    gap = max(place_gap_mm(geometry.table_to_robot(end)[0]), min_gap_mm)
    return end + outward * (config.DOMINO_SIZE_MM[1] + gap)


def place_gap_mm(x_robot_mm: float) -> float:
    """Separación con la ficha del extremo: mayor a la derecha de la cámara."""
    beyond = max(0.0, config.PLACE_GAP_FROM_X_MM - x_robot_mm)
    return config.PLACE_GAP_MM + config.PLACE_GAP_GROWTH_MM * beyond / 100.0


def find_pick(frame: np.ndarray, n: int, debug: dict | None = None) -> dict:
    """Respuesta para n (0-6); contrato en contract/topics.md.

    1. Juego: ¿n está en la mitad exterior de la ficha de un extremo? Si en ambos, gana el
       lugar más cercano al robot. Juego vacío: GAME_START_ROBOT_MM (side "center").
    2. Pool: la ficha con n más cercana al robot, dentro de REACH_*_MM y con espacio para la pinza.
    yaw = dirección de la mitad con n (ahora y donde debe quedar).
    `debug` (dict) recibe las vistas y las fichas para dibujar.
    """
    if not 0 <= n <= 6:
        return _answer(n, f"Invalid number {n} (must be 0-6)")
    try:
        view = geometry.locate_table(frame)
    except geometry.CalibrationError as e:
        return _answer(n, str(e))
    error = round(view.error_mm, 1)

    # Vistas solapadas; cada ficha va a la zona donde cae su centro
    game_img = geometry.warp_zone(frame, view, GAME_VIEW)
    pool_img = geometry.warp_zone(frame, view, POOL_VIEW)
    game = [t for t in tiles.detect(game_img, tiles.RIGHT)
            if t.ok and _robot_y(t, view, GAME_VIEW) >= BOUNDARY_Y]
    pool = [t for t in tiles.detect(pool_img, tiles.DOWN)
            if t.ok and _robot_y(t, view, POOL_VIEW) < BOUNDARY_Y]
    if debug is not None:
        debug.update(game_img=game_img, pool_img=pool_img, game=game, pool=pool)

    # --- 1. Extremos del juego (o juego vacío) ---
    start = False
    if not game:
        if tiles.bright_blobs(geometry.warp_zone(frame, view, config.GAME_ZONE_ROBOT_MM)):
            return _answer(n, "Game row not recognized (tiles touching or out of the zone?)",
                           aruco_error_mm=error)
        start, side = True, "center"
        place_table = np.float64(geometry.robot_to_table(config.GAME_START_ROBOT_MM))
    else:
        def game_center(t):
            return geometry.zone_px_to_table(t.center_px, view, GAME_VIEW)

        left = min(game, key=lambda t: game_center(t)[0])
        right = max(game, key=lambda t: game_center(t)[0])
        options = []
        for side, tile, outer_value, sign in (("left", left, left.values[0], -1),
                                              ("right", right, right.values[1], +1)):
            if outer_value != n:
                continue
            axis = np.float64(tile.axis)                   # izquierda → derecha
            end = np.float64(game_center(tile))
            place_table = _place_next_to(end, sign * axis, 0.0)
            x, y = geometry.table_to_robot(place_table)
            options.append((math.hypot(x, y), side, place_table, -sign * axis, end))
        if not options:
            return _answer(n, f"Number {n} not found at the ends of the game",
                           aruco_error_mm=error)
        options = [o for o in options if _reachable(o[0])]
        if not options:
            return _answer(n, f"Number {n} is at an end of the game the robot cannot reach",
                           aruco_error_mm=error)
        _, side, place_table, n_dir_place, end = min(options, key=lambda o: o[0])
    if debug is not None:
        debug["place_table"] = place_table

    # --- 2. Pool ---
    candidates = []
    for tile in pool:
        if n in tile.values:
            center = geometry.zone_px_to_table(tile.center_px, view, POOL_VIEW)
            x, y = geometry.table_to_robot(center)
            candidates.append((math.hypot(x, y), center, tile))
    if candidates and not any(_reachable(c[0]) for c in candidates):
        return _answer(n, f"The tiles with number {n} in the pool are out of the robot's reach",
                       side=side, aruco_error_mm=error)
    candidates = [c for c in candidates if _reachable(c[0])]
    if not candidates:
        place = None if start else _robot_pose(place_table, n_dir_place)
        return _answer(n, f"No tile with number {n} in the pool", side=side, place=place,
                       aruco_error_mm=error)
    # la más cercana con espacio para la pinza (across primero, si no along)
    room = gripper.Clearance(frame, view)
    chosen = None
    x0, y0, _, _ = geometry.zone_table(POOL_VIEW)
    k = config.WARP_PX_PER_MM
    for _, center, tile in sorted(candidates, key=lambda c: c[0]):
        # en el plano de la mesa, como la vista de espacio (sin corrección de altura)
        box_table = np.float64(tile.box) / k + [x0, y0]
        flat_center = np.float64(tile.center_px) / k + [x0, y0]
        grasps = room.grasps(flat_center, np.float64(tile.axis), box_table)
        if grasps:
            chosen = (center, tile, grasps[0])
            break
    if chosen is None:
        return _answer(n, f"No tile with number {n} in the pool has room for the gripper",
                       side=side, aruco_error_mm=error)
    center, tile, grasp = chosen
    axis = np.float64(tile.axis)                           # arriba → abajo
    n_dir_pick = -axis if tile.values[0] == n else axis    # mitad A (arriba) con n → apunta arriba
    pick = {**_robot_pose(center, n_dir_pick), "grasp": grasp.kind, "open_mm": grasp.open_mm}
    if start:  # cualquier sentido sirve: el que menos gira la muñeca
        poses = [_robot_pose(place_table, d) for d in ((1.0, 0.0), (-1.0, 0.0))]
        place = min(poses, key=lambda p: abs(math.remainder(p["yaw"] - pick["yaw"], math.tau)))
    else:
        if grasp.kind == "along":  # un dedo entra entre la ficha nueva y el extremo
            place_table = _place_next_to(end, -n_dir_place, config.FINGER_PAD_MM[0] + 3.0)
        place = _robot_pose(place_table, n_dir_place)
    short_mm, long_mm = config.DOMINO_SIZE_MM
    held = short_mm if grasp.kind == "across" else long_mm
    # across: los dedos abren lejos de la fila; along: abrir poco
    place["release_mm"] = float(round(min(grasp.open_mm, held + (16.0 if grasp.kind == "across" else 4.0)), 1))
    if debug is not None:
        debug["chosen"] = tile

    return _answer(n, None, found=True, tile=list(tile.values), side=side, pick=pick,
                   place=place, aruco_error_mm=error)


def draw(debug: dict) -> np.ndarray:
    """Vista del juego sobre la del pool con las fichas leídas (elegida y lugar en verde)."""
    def annotate(img, found):
        img = img.copy()
        for t in found:
            color = (0, 255, 0) if t is debug.get("chosen") else (0, 140, 255)
            cv2.polylines(img, [np.int32(t.box)], True, color, 2)
            x, y = np.int32(t.box.min(axis=0))
            cv2.putText(img, f"{t.values[0]}|{t.values[1]}", (x, max(y - 6, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        return img

    game = annotate(debug["game_img"], debug["game"])
    if "place_table" in debug:
        x0, y0, _, _ = geometry.zone_table(GAME_VIEW)
        k = config.WARP_PX_PER_MM
        px = (int((debug["place_table"][0] - x0) * k), int((debug["place_table"][1] - y0) * k))
        cv2.drawMarker(game, px, (0, 255, 0), cv2.MARKER_CROSS, 40, 3)
    pool = annotate(debug["pool_img"], debug["pool"])
    width = max(game.shape[1], pool.shape[1])
    padded = [cv2.copyMakeBorder(im, 0, 4, 0, width - im.shape[1], cv2.BORDER_CONSTANT)
              for im in (game, pool)]
    return np.vstack(padded)


def main() -> None:
    parser = argparse.ArgumentParser(description="Pool tile to grab for a number (0-6)")
    parser.add_argument("--image", required=True)
    parser.add_argument("--number", type=int, required=True)
    parser.add_argument("--debug", help="save the game and pool views with the tiles read here")
    args = parser.parse_args()

    frame = cv2.imread(args.image)
    if frame is None:
        raise SystemExit(f"Cannot read {args.image}")
    debug = {} if args.debug else None
    print(json.dumps(find_pick(frame, args.number, debug), indent=2))
    if args.debug and "game_img" in debug:
        Path(args.debug).parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(args.debug, draw(debug))


if __name__ == "__main__":
    main()
