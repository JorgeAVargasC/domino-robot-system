"""Lente + ArUco → vista cenital → marco robot.

Los ArUco se ubican en el marco robot con los centros medidos con el robot
(config.ARUCO_ROBOT_MM). El marco "mesa" es el robot reflejado en x, para que la imagen
quede derecha: mesa (mm) = (-x_robot, y_robot).

H: px sin distorsión → mm de mesa (plano z = 0). Nunca se corrige la imagen entera (el
modelo de la lente se dobla en las esquinas): solo puntos, y la vista cenital punto a punto.
"""
import re
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

import config

ROOT = Path(__file__).resolve().parent


class CalibrationError(Exception):
    """Faltan ArUco o la imagen no viene de la cámara calibrada."""


def _load_intrinsics(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """K (3x3) y D (k1, k2, p1, p2, k3) de un ost.yaml."""
    text = path.read_text(encoding="utf-8")

    def matrix(name: str) -> np.ndarray:
        m = re.search(rf"^{name}:.*?data:\s*\[(.*?)\]", text, re.S | re.M)
        return np.float64([v for v in re.split(r"[,\s]+", m.group(1)) if v])

    return matrix("camera_matrix").reshape(3, 3), matrix("distortion_coefficients")


K, D = _load_intrinsics(ROOT / config.CAMERA_CALIBRATION_FILE)
_ARUCO = cv2.aruco.ArucoDetector(
    cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, config.ARUCO_DICT))
)
# Esquinas de un marcador respecto a su centro, orden OpenCV (TL, TR, BR, BL), marco mesa
_SQUARE = np.float64([[-1, -1], [1, -1], [1, 1], [-1, 1]]) / 2 * config.ARUCO_SIZE_MM


def robot_to_table(xy) -> tuple[float, float]:
    return -float(xy[0]), float(xy[1])


def table_to_robot(xy) -> tuple[float, float]:
    return -float(xy[0]), float(xy[1])  # el reflejo es su propia inversa


def table_angle_to_robot(angle_rad: float) -> float:
    """Dirección en la mesa → dirección en el robot (reflejo en x)."""
    return float(np.arctan2(np.sin(angle_rad), -np.cos(angle_rad)))


def zone_table(zone_robot) -> tuple[float, float, float, float]:
    """Zona (x_min, y_min, x_max, y_max) del robot → (x0, y0, x1, y1) de la mesa."""
    x_min, y_min, x_max, y_max = zone_robot
    return -x_max, y_min, -x_min, y_max


@dataclass
class TableView:
    H: np.ndarray                  # px sin distorsión → mm de mesa (z = 0)
    camera_xy: np.ndarray          # posición aproximada de la cámara sobre la mesa (mm)
    camera_height: float           # altura aproximada de la cámara (mm)
    error_mm: float                # error RMS de las esquinas ArUco
    markers: list[int]             # ids usados


def locate_table(frame: np.ndarray) -> TableView:
    if (frame.shape[1], frame.shape[0]) != config.CAMERA_RESOLUTION:
        raise CalibrationError(
            f"Frame is {frame.shape[1]}x{frame.shape[0]}, expected {config.CAMERA_RESOLUTION}"
        )
    corners, ids, _ = _ARUCO.detectMarkers(frame)
    seen = {} if ids is None else {
        int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners)
        if int(i) in config.ARUCO_ROBOT_MM
    }
    if len(seen) < config.MIN_ARUCO_VISIBLE:
        raise CalibrationError(
            f"Only ArUco {sorted(seen)} visible, need {config.MIN_ARUCO_VISIBLE} of "
            f"{sorted(config.ARUCO_ROBOT_MM)}"
        )

    used = sorted(seen)
    obj = np.vstack([
        np.float64(robot_to_table(config.ARUCO_ROBOT_MM[i])) + _SQUARE for i in used
    ])
    img = np.vstack([seen[i] for i in used]).astype(np.float64)
    und = cv2.undistortPoints(img.reshape(-1, 1, 2), K, D, P=K)
    H, _ = cv2.findHomography(und, obj)
    fitted = cv2.perspectiveTransform(und, H).reshape(-1, 2)
    error = float(np.sqrt(np.mean(np.sum((fitted - obj) ** 2, axis=1))))

    # Posición de la cámara: solo para el paralaje por la altura de la ficha (pocos mm)
    _, rvec, tvec = cv2.solvePnP(np.c_[obj, np.zeros(len(obj))], img, K, D,
                                 flags=cv2.SOLVEPNP_IPPE)
    R, _ = cv2.Rodrigues(rvec)
    cam = -R.T @ tvec.ravel()      # marco mesa: z entra en la mesa, la cámara tiene z < 0
    return TableView(H, cam[:2], float(-cam[2]), error, used)


WARP_MAP_STEP = 4  # la proyección se calcula cada 4 px y se interpola: el mapa es suave


_MAP_CACHE: dict = {}  # (zona, k) -> (H, mapas): la cámara está fija, H casi no cambia


def warp_zone(frame: np.ndarray, view: TableView, zone_robot, k: float | None = None) -> np.ndarray:
    """Vista cenital de una zona: px (u, v) = mesa (x0 + u / k, y0 + v / k)."""
    k = k or config.WARP_PX_PER_MM
    key = (tuple(zone_robot), k)
    cached = _MAP_CACHE.get(key)
    if cached is None or not _same_view(cached[0], view.H, zone_robot):
        cached = (view.H.copy(), _warp_maps(view, zone_robot, k))
        _MAP_CACHE[key] = cached
    maps = cached[1]
    return cv2.remap(frame, maps[..., 0], maps[..., 1], cv2.INTER_LINEAR)


def _same_view(H_old: np.ndarray, H_new: np.ndarray, zone_robot, tol_px: float = 0.3) -> bool:
    """Las esquinas de la zona caen en los mismos px (± tol_px) con las dos homografías."""
    x0, y0, x1, y1 = zone_table(zone_robot)
    corners = np.float64([[x0, y0], [x1, y0], [x1, y1], [x0, y1]]).reshape(-1, 1, 2)
    old = cv2.perspectiveTransform(corners, np.linalg.inv(H_old))
    new = cv2.perspectiveTransform(corners, np.linalg.inv(H_new))
    return float(np.abs(old - new).max()) < tol_px


def _warp_maps(view: TableView, zone_robot, k: float) -> np.ndarray:
    x0, y0, x1, y1 = zone_table(zone_robot)
    w, h = round((x1 - x0) * k), round((y1 - y0) * k)
    step = WARP_MAP_STEP
    gw, gh = w // step + 2, h // step + 2
    u, v = np.meshgrid(np.arange(gw, dtype=np.float64) * step, np.arange(gh, dtype=np.float64) * step)
    mm = np.c_[x0 + u.ravel() / k, y0 + v.ravel() / k].reshape(-1, 1, 2)
    und = cv2.perspectiveTransform(mm, np.linalg.inv(view.H)).reshape(-1, 2)
    # px sin distorsión → rayos normalizados → px originales (con distorsión)
    rays = np.c_[und, np.ones(len(und))] @ np.linalg.inv(K).T
    px, _ = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), K, D)
    coarse = px.reshape(gh, gw, 2).astype(np.float32)
    # interpolación exacta: el px (u, v) cae en (u / step, v / step) de la rejilla gruesa
    fu, fv = np.meshgrid(np.arange(w, dtype=np.float32) / step, np.arange(h, dtype=np.float32) / step)
    return cv2.remap(coarse, fu, fv, cv2.INTER_LINEAR)


def zone_px_to_table(pt, view: TableView, zone_robot) -> tuple[float, float]:
    """Px de warp_zone (cara superior) → mm de mesa del centro de la ficha.

    La vista está en el plano de la mesa; la cara superior está DOMINO_THICKNESS_MM más
    arriba y se ve desplazada lejos del punto bajo la cámara. Esto deshace ese corrimiento.
    """
    x0, y0, _, _ = zone_table(zone_robot)
    k = config.WARP_PX_PER_MM
    p = np.float64([x0 + pt[0] / k, y0 + pt[1] / k])
    scale = 1.0 - config.DOMINO_THICKNESS_MM / view.camera_height
    x, y = view.camera_xy + (p - view.camera_xy) * scale
    return float(x), float(y)
