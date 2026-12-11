#!/usr/bin/env python3
"""Vista en una ventana redimensionable de ArUco y reconocimiento de fichas.

Desde la raíz del repositorio:
    tile-vision/.venv/Scripts/python tile-vision/TEST/preview_test.py

Usa 1-6 para comprobar un número, TAB para cambiar la vista y ESC para salir.
"""
import argparse
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")

import cv2
import numpy as np

VISION_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VISION_ROOT))

import config
import geometry
import pick
from node import fresh_frame, open_camera


BLUE = (255, 0, 0)
GREEN = (0, 255, 0)
RED = (0, 0, 255)
WHITE = (255, 255, 255)
WINDOW_NAME = "Tile vision preview"
DISPLAY_MODES = ("split", "live", "tiles")


def _put_text(image: np.ndarray, text: str, origin: tuple[int, int],
              color: tuple[int, int, int] = WHITE, scale: float = 0.62) -> None:
    """Dibuja texto legible sobre fondos claros y oscuros."""
    cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 4,
                cv2.LINE_AA)
    cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2,
                cv2.LINE_AA)


def _draw_markers(frame: np.ndarray) -> tuple[np.ndarray, list[int]]:
    """Dibuja las esquinas detectadas y devuelve sus IDs."""
    # locate_table usa el mismo detector, pero no expone sus esquinas para dibujarlas.
    corners, ids, _ = geometry._ARUCO.detectMarkers(frame)
    visual = frame.copy()
    if ids is None:
        return visual, []

    marker_ids = [int(marker_id) for marker_id in ids.ravel()]
    cv2.aruco.drawDetectedMarkers(visual, corners, ids, GREEN)
    for corner, marker_id in zip(corners, marker_ids):
        polygon = np.rint(corner.reshape(4, 2)).astype(np.int32)
        center = tuple(np.mean(polygon, axis=0).astype(int))
        _put_text(visual, f"ID {marker_id}", center, GREEN, 0.55)
    return visual, marker_ids


def _matching_tiles(debug: dict, number: int) -> list:
    """Fichas del pool que el reconocedor existente leyó con el número seleccionado."""
    return [tile for tile in debug.get("pool", [])
            if tile.ok and number in tile.values]


def _selected_number(key: int, current_number: int) -> int:
    """Actualiza la selección solo cuando se pulsa una tecla entre 1 y 6."""
    return key - ord("0") if ord("1") <= key <= ord("6") else current_number


def _draw_diagnostics(debug: dict, number: int, matches: list, marker_ids: list[int],
                      answer: dict) -> np.ndarray:
    """Presenta las vistas y las lecturas producidas por pick.find_pick."""
    if "game_img" in debug:
        visual = pick.draw(debug)
        pool_y = debug["game_img"].shape[0] + 4
        highlighted = [debug.get("chosen")] if debug.get("chosen") is not None else matches
        for tile in highlighted:
            if tile is not None and tile.ok and number in tile.values:
                box = np.rint(tile.box).astype(np.int32)
                cv2.polylines(visual, [box], True, BLUE, 3, cv2.LINE_AA)
                x, y = box.min(axis=0)
                _put_text(visual, f"Selected {number}", (int(x), max(pool_y + int(y) - 8, pool_y + 18)),
                          BLUE, 0.55)
    else:
        visual = np.zeros((480, 900, 3), dtype=np.uint8)
        _put_text(visual, "Tile views unavailable: table calibration is incomplete",
                  (18, 245), RED, 0.65)

    matched = bool(matches)
    state = "RECOGNIZED IN POOL" if matched else "NOT RECOGNIZED IN POOL"
    state_color = BLUE if matched else RED
    header = np.zeros((104, visual.shape[1], 3), dtype=np.uint8)
    _put_text(header, f"Selected number: {number}  |  {state}", (12, 27), state_color)
    _put_text(header, f"Detected ArUco IDs: {marker_ids or 'none'}", (12, 54), GREEN)

    error = answer.get("aruco_error_mm")
    measurement = f"Table fit error: {error} mm" if error is not None else "Table fit error: unavailable"
    _put_text(header, measurement, (12, 81), WHITE, 0.55)
    return np.vstack((header, visual))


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


def process_frame(frame: np.ndarray, number: int, fps: float = 0.0
                  ) -> tuple[np.ndarray, np.ndarray, dict]:
    """Ejecuta el reconocimiento original y prepara ambas ventanas de visualización."""
    debug: dict = {}
    answer = pick.find_pick(frame, number, debug)
    visual, marker_ids = _draw_markers(frame)
    matches = _matching_tiles(debug, number)
    live = _annotate_live(visual, number, matches, marker_ids, answer, fps)
    diagnostics = _draw_diagnostics(debug, number, matches, marker_ids, answer)
    return live, diagnostics, answer


def _fit_image(image: np.ndarray, width: int, height: int) -> np.ndarray:
    """Redimensiona sin recortar ni deformar el contenido."""
    scale = min(width / image.shape[1], height / image.shape[0])
    size = (max(1, round(image.shape[1] * scale)),
            max(1, round(image.shape[0] * scale)))
    interpolation = cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR
    return cv2.resize(image, size, interpolation=interpolation)


def _compose_display(live: np.ndarray, diagnostics: np.ndarray, width: int,
                     height: int, mode: str) -> np.ndarray:
    """Combina los paneles en una ventana y adapta el diseño a su tamaño actual."""
    canvas = np.full((height, width, 3), 24, dtype=np.uint8)
    header_height = min(52, max(36, round(height * 0.065)))
    title = {
        "split": "Split view | TAB: camera / tiles",
        "live": "Live camera | TAB: tiles",
        "tiles": "Tile recognition | TAB: split / camera",
    }[mode]
    _put_text(canvas, title, (12, header_height - 10), WHITE, 0.58)

    margin = 8
    content_y = header_height + margin
    content_height = max(1, height - content_y - margin)
    if mode == "live":
        image = _fit_image(live, width - 2 * margin, content_height)
        x = (width - image.shape[1]) // 2
        y = content_y + (content_height - image.shape[0]) // 2
        canvas[y:y + image.shape[0], x:x + image.shape[1]] = image
    elif mode == "tiles":
        image = _fit_image(diagnostics, width - 2 * margin, content_height)
        x = (width - image.shape[1]) // 2
        y = content_y + (content_height - image.shape[0]) // 2
        canvas[y:y + image.shape[0], x:x + image.shape[1]] = image
    else:
        gap = margin
        side_width = max(1, round(width * 0.32))
        live_width = max(1, width - side_width - 3 * margin)
        live_view = _fit_image(live, live_width, content_height)
        live_x = margin + (live_width - live_view.shape[1]) // 2
        live_y = content_y + (content_height - live_view.shape[0]) // 2
        canvas[live_y:live_y + live_view.shape[0],
               live_x:live_x + live_view.shape[1]] = live_view

        panel_x = margin + live_width + gap
        panel_width = max(1, width - panel_x - margin)
        panel = _fit_image(diagnostics, panel_width, content_height)
        panel_y = content_y + (content_height - panel.shape[0]) // 2
        canvas[panel_y:panel_y + panel.shape[0],
               panel_x:panel_x + panel.shape[1]] = panel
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
    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_NAME, 1280, 720)
    print("Press 1-6 to select, TAB to change view, and ESC to exit.", flush=True)
    selected_number = 1
    display_mode = "split"
    fps = 0.0
    frame_count = 0
    fps_started = time.perf_counter()
    camera_warning_shown = False

    try:
        while True:
            frame = fresh_frame(cap)
            if frame is None:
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

            live, diagnostics, _ = process_frame(frame, selected_number, fps)
            width, height = _window_size(WINDOW_NAME)
            display = _compose_display(live, diagnostics, width, height, display_mode)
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
