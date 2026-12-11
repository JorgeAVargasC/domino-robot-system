#!/usr/bin/env python3
"""Vista en una ventana redimensionable de ArUco y reconocimiento de fichas.

Desde la raíz del repositorio:
    tile-vision/.venv/Scripts/python tile-vision/preview.py

Usa 1-6 para comprobar un número, TAB para cambiar la vista y ESC para salir.
"""
import argparse
import os
import threading
import time

os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")

import cv2
import numpy as np

import config
import geometry
import pick
from node import open_camera


BLUE = (255, 0, 0)
GREEN = (0, 255, 0)
RED = (0, 0, 255)
WHITE = (255, 255, 255)
WINDOW_NAME = "Tile vision preview"
DISPLAY_MODES = ("dashboard", "live", "tiles")


def _put_text(image: np.ndarray, text: str, origin: tuple[int, int],
              color: tuple[int, int, int] = WHITE, scale: float = 0.62) -> None:
    """Dibuja texto legible sobre fondos claros y oscuros."""
    cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 4,
                cv2.LINE_AA)
    cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2,
                cv2.LINE_AA)


def _matching_tiles(debug: dict, number: int) -> list:
    """Fichas del pool que el reconocedor existente leyó con el número seleccionado."""
    return [tile for tile in debug.get("pool", [])
            if tile.ok and number in tile.values]


def _selected_number(key: int, current_number: int) -> int:
    """Actualiza la selección solo cuando se pulsa una tecla entre 1 y 6."""
    return key - ord("0") if ord("1") <= key <= ord("6") else current_number


def _measure_markers(corners: list, marker_ids: list[int], table_view) -> tuple[list[dict], list[dict]]:
    """Calcula centro, tamaño y distancias en px; convierte a mm con la homografía actual."""
    records = []
    for corner, marker_id in zip(corners, marker_ids):
        points_px = corner.reshape(4, 2).astype(np.float64)
        side_px = np.linalg.norm(np.roll(points_px, -1, axis=0) - points_px, axis=1)
        record = {
            "id": marker_id,
            "center_px": points_px.mean(axis=0),
            "size_px": (float(np.mean(side_px[::2])), float(np.mean(side_px[1::2]))),
            "center_robot_mm": None,
            "size_mm": None,
        }
        if table_view is not None:
            undistorted = cv2.undistortPoints(
                points_px.reshape(-1, 1, 2), geometry.K, geometry.D, P=geometry.K
            )
            points_table = cv2.perspectiveTransform(
                undistorted.reshape(1, 4, 2), table_view.H
            ).reshape(4, 2)
            side_mm = np.linalg.norm(np.roll(points_table, -1, axis=0) - points_table, axis=1)
            center_table = points_table.mean(axis=0)
            record["center_robot_mm"] = geometry.table_to_robot(center_table)
            record["size_mm"] = (float(np.mean(side_mm[::2])), float(np.mean(side_mm[1::2])))
        records.append(record)

    records.sort(key=lambda record: record["id"])
    pairs = []
    for index, first in enumerate(records):
        for second in records[index + 1:]:
            distance_px = float(np.linalg.norm(first["center_px"] - second["center_px"]))
            distance_mm = None
            if first["center_robot_mm"] is not None and second["center_robot_mm"] is not None:
                distance_mm = float(np.linalg.norm(
                    np.asarray(first["center_robot_mm"]) - np.asarray(second["center_robot_mm"])
                ))
            pairs.append({
                "ids": (first["id"], second["id"]),
                "distance_px": distance_px,
                "distance_mm": distance_mm,
            })
    return records, pairs


def _tile_measurements(tiles: list, zone: tuple, table_view, zone_name: str) -> list[dict]:
    """Añade posición del robot y dimensiones a las fichas reconocidas por tiles.detect."""
    ordered = sorted(
        tiles,
        key=lambda tile: (tile.center_px[0], tile.center_px[1])
        if zone_name == "GAME" else (tile.center_px[1], tile.center_px[0]),
    )
    readings = []
    for index, tile in enumerate(ordered, start=1):
        sides_px = np.linalg.norm(np.roll(tile.box, -1, axis=0) - tile.box, axis=1)
        size_mm = sorted(float(side) / config.WARP_PX_PER_MM for side in sides_px)
        center_robot_mm = None
        if table_view is not None:
            center_table = geometry.zone_px_to_table(tile.center_px, table_view, zone)
            center_robot_mm = geometry.table_to_robot(center_table)
        readings.append({
            "index": index,
            "tile": tile,
            "center_robot_mm": center_robot_mm,
            "center_zone_px": tile.center_px,
            "size_mm": (size_mm[0], size_mm[-1]),
        })
    return readings


def _marker_lines(records: list[dict], pairs: list[dict], table_view) -> list[str]:
    """Formatea mediciones del marcador en líneas compactas para el panel."""
    lines = []
    if table_view is None:
        lines.append("Calibrated mm: unavailable (need enough ArUco)")
    else:
        lines.append(f"Table RMS: {table_view.error_mm:.1f} mm | used IDs: {table_view.markers}")

    for marker in records:
        x_px, y_px = marker["center_px"]
        if marker["center_robot_mm"] is None:
            lines.append(f"ID {marker['id']} px({x_px:.0f},{y_px:.0f}) | mm unavailable")
        else:
            x_mm, y_mm = marker["center_robot_mm"]
            lines.append(f"ID {marker['id']} px({x_px:.0f},{y_px:.0f}) R({x_mm:.0f},{y_mm:.0f})mm")
        width_px, height_px = marker["size_px"]
        if marker["size_mm"] is None:
            lines.append(f"  size~ {width_px:.0f}x{height_px:.0f} px")
        else:
            width_mm, height_mm = marker["size_mm"]
            lines.append(
                f"  size~ {width_px:.0f}x{height_px:.0f} px / {width_mm:.0f}x{height_mm:.0f} mm"
            )

    if not records:
        lines.append("No ArUco markers detected")
    for pair in pairs:
        first, second = pair["ids"]
        if pair["distance_mm"] is None:
            lines.append(f"{first}-{second}: {pair['distance_px']:.0f} px")
        else:
            lines.append(
                f"{first}-{second}: {pair['distance_px']:.0f} px / {pair['distance_mm']:.0f} mm"
            )
    return lines


def _draw_measurement_panel(records: list[dict], pairs: list[dict], table_view,
                            width: int, height: int) -> np.ndarray:
    """Dibuja posiciones, tamaños y distancias ArUco en un panel legible."""
    panel = np.full((height, width, 3), 34, dtype=np.uint8)
    lines = _marker_lines(records, pairs, table_view)
    _put_text(panel, f"ARUCO (px frame, R robot mm) - {len(records)}",
              (10, 23), GREEN, 0.48)
    line_height = max(11, min(22, (height - 34) // max(1, len(lines))))
    scale = max(0.27, min(0.48, line_height / 30))
    visible_lines = max(1, (height - 37) // line_height)
    for index, line in enumerate(lines[:visible_lines]):
        y = 31 + (index + 1) * line_height
        if y >= height - 2:
            break
        _put_text(panel, line, (10, y), WHITE, scale)
    if len(lines) > visible_lines:
        _put_text(panel, f"+ {len(lines) - visible_lines} more; enlarge window",
                  (10, height - 4), WHITE, 0.3)
    return panel


def _tile_line(reading: dict) -> str:
    tile = reading["tile"]
    width_mm, length_mm = reading["size_mm"]
    x_px, y_px = reading["center_zone_px"]
    center = reading["center_robot_mm"]
    if center is None:
        position = "R(mm n/a)"
    else:
        position = f"R({center[0]:.0f},{center[1]:.0f})"
    return (f"T{reading['index']} {tile.values[0]}|{tile.values[1]} "
            f"p({x_px:.0f},{y_px:.0f}) {position} ~{width_mm:.0f}x{length_mm:.0f}mm")


def _draw_zone_panel(image: np.ndarray | None, readings: list[dict], zone_name: str,
                     selected_number: int, width: int, height: int) -> np.ndarray:
    """Dibuja una vista cenital de juego/pool y sus valores y posiciones."""
    panel = np.full((height, width, 3), 30, dtype=np.uint8)
    title_height = min(27, max(21, round(height * 0.11)))
    footer_height = min(round(height * 0.43), max(44, round(height * 0.36)))
    title = f"{zone_name} | {len(readings)} | p=zone px, R=robot mm"
    _put_text(panel, title, (8, title_height - 6), GREEN, 0.45)

    image_height = max(1, height - title_height - footer_height - 5)
    if image is not None:
        annotated = image.copy()
        for reading in readings:
            tile = reading["tile"]
            box = np.rint(tile.box).astype(np.int32)
            is_selected = zone_name == "POOL" and selected_number in tile.values
            color = BLUE if is_selected else GREEN
            cv2.polylines(annotated, [box], True, color, 3, cv2.LINE_AA)
            x, y = box.min(axis=0)
            _put_text(annotated, f"{tile.values[0]}|{tile.values[1]}",
                      (int(x), max(18, int(y) - 6)), color, 0.65)
        fitted = _fit_image(annotated, width - 12, image_height)
        x = (width - fitted.shape[1]) // 2
        y = title_height + (image_height - fitted.shape[0]) // 2
        panel[y:y + fitted.shape[0], x:x + fitted.shape[1]] = fitted
    else:
        _put_text(panel, "Waiting for ArUco calibration", (10, title_height + 28), RED, 0.38)

    footer_y = height - footer_height
    lines = [_tile_line(reading) for reading in readings]
    rows_per_column = max(1, (footer_height - 17) // 15)
    capacity = rows_per_column * 2
    line_height = max(12, min(17, (footer_height - 17) // rows_per_column))
    scale = max(0.27, min(0.4, line_height / 38))
    column_width = max(1, (width - 16) // 2)
    for index, (line, reading) in enumerate(zip(lines[:capacity], readings[:capacity])):
        column, row = divmod(index, rows_per_column)
        is_selected = (zone_name == "POOL"
                       and selected_number in reading["tile"].values)
        color = BLUE if is_selected else WHITE
        _put_text(panel, line, (8 + column * column_width, footer_y + 15 + row * line_height),
                  color, scale)
    if len(lines) > capacity:
        _put_text(panel, f"+ {len(lines) - capacity} more (TAB for full view)",
                  (8, height - 3), WHITE, 0.3)
    return panel


def _compose_dashboard(live: np.ndarray, data: dict, width: int, height: int,
                      selected_number: int) -> np.ndarray:
    """Distribuye cámara, ArUco y las dos zonas de fichas en una sola pantalla."""
    canvas = np.full((height, width, 3), 20, dtype=np.uint8)
    header_height = min(52, max(36, round(height * 0.065)))
    matches = data["matches"]
    status = "RECOGNIZED" if matches else "NOT RECOGNIZED"
    status_color = BLUE if matches else RED
    _put_text(canvas, f"DOMINO VISION | number {selected_number}: {status} | 1-6 select, TAB views, ESC exit",
              (10, header_height - 10), status_color, 0.52)

    margin, gap = 8, 8
    usable_height = height - header_height - 2 * margin
    bottom_height = max(1, round(usable_height * 0.37))
    top_height = max(1, usable_height - bottom_height - gap)
    top_y = header_height + margin
    usable_width = width - 2 * margin - gap
    camera_width = max(1, round(usable_width * 0.65))
    info_width = max(1, usable_width - camera_width)

    camera = _fit_image(live, camera_width, top_height)
    camera_x = margin + (camera_width - camera.shape[1]) // 2
    camera_y = top_y + (top_height - camera.shape[0]) // 2
    canvas[camera_y:camera_y + camera.shape[0], camera_x:camera_x + camera.shape[1]] = camera

    info_x = margin + camera_width + gap
    info_panel = _draw_measurement_panel(
        data["markers"], data["marker_pairs"], data["table_view"], info_width, top_height
    )
    canvas[top_y:top_y + top_height, info_x:info_x + info_width] = info_panel

    bottom_y = top_y + top_height + gap
    zone_width = max(1, (width - 2 * margin - gap) // 2)
    game_panel = _draw_zone_panel(
        data["game_img"], data["game_tiles"], "GAME", selected_number, zone_width, bottom_height
    )
    pool_x = margin + zone_width + gap
    pool_panel = _draw_zone_panel(
        data["pool_img"], data["pool_tiles"], "POOL", selected_number, zone_width, bottom_height
    )
    canvas[bottom_y:bottom_y + bottom_height, margin:margin + zone_width] = game_panel
    canvas[bottom_y:bottom_y + bottom_height, pool_x:pool_x + zone_width] = pool_panel
    return canvas


def _compose_tile_details(data: dict, width: int, height: int,
                          selected_number: int) -> np.ndarray:
    """Muestra el game y el pool ampliados, con espacio para sus lecturas."""
    canvas = np.full((height, width, 3), 20, dtype=np.uint8)
    header_height = min(52, max(36, round(height * 0.065)))
    _put_text(canvas, f"TILE DETAILS | number {selected_number} | TAB: dashboard / camera",
              (10, header_height - 10), WHITE, 0.55)
    margin, gap = 8, 8
    panel_width = max(1, (width - 2 * margin - gap) // 2)
    panel_height = max(1, height - header_height - 2 * margin)
    y = header_height + margin
    game_panel = _draw_zone_panel(
        data["game_img"], data["game_tiles"], "GAME", selected_number, panel_width, panel_height
    )
    pool_panel = _draw_zone_panel(
        data["pool_img"], data["pool_tiles"], "POOL", selected_number, panel_width, panel_height
    )
    canvas[y:y + panel_height, margin:margin + panel_width] = game_panel
    pool_x = margin + panel_width + gap
    canvas[y:y + panel_height, pool_x:pool_x + panel_width] = pool_panel
    return canvas


def _annotate_live(visual: np.ndarray, number: int, matches: list, marker_ids: list[int],
                   answer: dict, fps: float) -> np.ndarray:
    """Añade selección, estado, IDs y mediciones disponibles a la cámara en vivo."""
    matched = bool(matches)
    state = "RECOGNIZED IN POOL" if matched else "NOT RECOGNIZED IN POOL"
    state_color = BLUE if matched else RED
    calibration_ids = sorted(set(marker_ids) & set(config.ARUCO_ROBOT_MM))
    lines = [
        (f"Selected number {number}: {state}", state_color),
        (f"ArUco detected: {marker_ids or 'none'} | calibration IDs: {calibration_ids or 'none'}", GREEN),
    ]

    error = answer.get("aruco_error_mm")
    if error is not None:
        lines.append((f"Table fit error: {error:.1f} mm", WHITE))
    message = answer.get("message")
    if message:
        lines.append((str(message), RED if not matched else WHITE))
    lines.append(("Keys 1-6: select | TAB: view | ESC: exit", WHITE))

    for index, (text, color) in enumerate(lines):
        _put_text(visual, text[:110], (12, 28 + index * 27), color)
    _put_text(visual, f"{fps:.1f} FPS", (visual.shape[1] - 125, 28), WHITE)
    return visual


def analyze(frame: np.ndarray, number: int) -> dict:
    """Detección completa (lenta): corre en el hilo de análisis, no en el de la ventana."""
    debug: dict = {}
    answer = pick.find_pick(frame, number, debug)
    corners, ids, _ = geometry._ARUCO.detectMarkers(frame)
    marker_ids = [] if ids is None else [int(i) for i in ids.ravel()]
    try:
        table_view = geometry.locate_table(frame)
    except geometry.CalibrationError:
        table_view = None
    markers, marker_pairs = _measure_markers(corners, marker_ids, table_view)
    return {
        "number": number,
        "answer": answer,
        "corners": corners,
        "ids": ids,
        "marker_ids": marker_ids,
        "data": {
            "table_view": table_view,
            "markers": markers,
            "marker_pairs": marker_pairs,
            "matches": _matching_tiles(debug, number),
            "game_img": debug.get("game_img"),
            "pool_img": debug.get("pool_img"),
            "game_tiles": _tile_measurements(
                debug.get("game", []), config.GAME_ZONE_ROBOT_MM, table_view, "GAME"
            ),
            "pool_tiles": _tile_measurements(
                debug.get("pool", []), config.POOL_ZONE_ROBOT_MM, table_view, "POOL"
            ),
        },
    }


def render_live(frame: np.ndarray, result: dict, number: int, fps: float) -> np.ndarray:
    """Cuadro actual con los ArUco y el estado del último análisis (rápido)."""
    visual = frame.copy()
    if result["ids"] is not None:
        cv2.aruco.drawDetectedMarkers(visual, result["corners"], result["ids"], GREEN)
        for corner, marker_id in zip(result["corners"], result["marker_ids"]):
            x, y = np.rint(corner.reshape(4, 2)).astype(np.int32).min(axis=0)
            _put_text(visual, f"ID {marker_id}", (int(x), max(18, int(y) - 6)), GREEN, 0.55)
    return _annotate_live(visual, number, result["data"]["matches"], result["marker_ids"],
                          result["answer"], fps)


class Analyzer(threading.Thread):
    """Analiza el último cuadro en segundo plano; la ventana nunca espera la detección."""

    def __init__(self) -> None:
        super().__init__(daemon=True)
        self._lock = threading.Lock()
        self._new = threading.Event()
        self._frame: np.ndarray | None = None
        self._number = 1
        self.result: dict | None = None
        self.rate = 0.0  # análisis por segundo

    def submit(self, frame: np.ndarray, number: int) -> None:
        with self._lock:
            self._frame, self._number = frame, number
        self._new.set()

    def run(self) -> None:
        count, started = 0, time.perf_counter()
        while True:
            self._new.wait()
            self._new.clear()
            with self._lock:
                frame, number = self._frame, self._number
            self.result = analyze(frame, number)
            count += 1
            elapsed = time.perf_counter() - started
            if elapsed >= 1.0:
                self.rate, count, started = count / elapsed, 0, time.perf_counter()


def _fit_image(image: np.ndarray, width: int, height: int) -> np.ndarray:
    """Redimensiona sin recortar ni deformar el contenido."""
    width, height = max(1, width), max(1, height)
    scale = min(width / image.shape[1], height / image.shape[0])
    size = (max(1, round(image.shape[1] * scale)),
            max(1, round(image.shape[0] * scale)))
    interpolation = cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR
    return cv2.resize(image, size, interpolation=interpolation)


def _compose_display(live: np.ndarray, data: dict, width: int, height: int,
                     mode: str, selected_number: int) -> np.ndarray:
    """Renderiza el dashboard completo o una vista ampliada dentro de la misma ventana."""
    if mode == "dashboard":
        return _compose_dashboard(live, data, width, height, selected_number)
    if mode == "tiles":
        return _compose_tile_details(data, width, height, selected_number)

    canvas = np.full((height, width, 3), 24, dtype=np.uint8)
    header_height = min(52, max(36, round(height * 0.065)))
    _put_text(canvas, "LIVE CAMERA | TAB: dashboard / tiles",
              (12, header_height - 10), WHITE, 0.58)
    margin = 8
    content_y = header_height + margin
    content_height = max(1, height - content_y - margin)
    image = _fit_image(live, width - 2 * margin, content_height)
    x = (width - image.shape[1]) // 2
    y = content_y + (content_height - image.shape[0]) // 2
    canvas[y:y + image.shape[0], x:x + image.shape[1]] = image
    return canvas


def _window_size(window_name: str) -> tuple[int, int]:
    """Devuelve el área visible de la ventana, con un tamaño inicial seguro."""
    _, _, width, height = cv2.getWindowImageRect(window_name)
    if width < 320 or height < 240:
        return 1280, 720
    return width, height


def _next_display_mode(key: int, current_mode: str) -> str:
    """Cicla entre vista combinada, cámara y reconocimiento."""
    if key != 9:
        return current_mode
    return DISPLAY_MODES[(DISPLAY_MODES.index(current_mode) + 1) % len(DISPLAY_MODES)]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cam", type=int, default=None,
                        help="camera index; by default, select the configured camera by name")
    args = parser.parse_args()

    cap = open_camera(args.cam)
    # MJPG: a 1920x1080 muchas cámaras USB solo dan ~5 FPS sin comprimir
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAMERA_RESOLUTION[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAMERA_RESOLUTION[1])
    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_NAME, 1280, 720)
    print("Press 1-6 to select, TAB to change view, and ESC to exit.", flush=True)
    selected_number = 1
    display_mode = "dashboard"
    fps = 0.0
    frame_count = 0
    fps_started = time.perf_counter()
    camera_warning_shown = False
    analyzer = Analyzer()
    analyzer.start()

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                if not camera_warning_shown:
                    print("Camera frame unavailable; waiting for the next frame.", flush=True)
                    camera_warning_shown = True
                key = cv2.waitKey(30) & 0xFF
                if key == 27:
                    break
                selected_number = _selected_number(key, selected_number)
                display_mode = _next_display_mode(key, display_mode)
                continue

            camera_warning_shown = False
            frame_count += 1
            now = time.perf_counter()
            elapsed = now - fps_started
            if elapsed >= 1.0:
                fps = frame_count / elapsed
                frame_count = 0
                fps_started = now

            analyzer.submit(frame, selected_number)
            result = analyzer.result
            if result is None:
                display = _fit_image(frame, *_window_size(WINDOW_NAME))
            else:
                live = render_live(frame, result, selected_number, fps)
                _put_text(live, f"analysis {analyzer.rate:.1f}/s", (live.shape[1] - 260, 56), WHITE)
                width, height = _window_size(WINDOW_NAME)
                display = _compose_display(live, result["data"], width, height, display_mode,
                                           selected_number)
            cv2.imshow(WINDOW_NAME, display)

            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                break
            selected_number = _selected_number(key, selected_number)
            display_mode = _next_display_mode(key, display_mode)
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
