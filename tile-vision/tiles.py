"""Fichas en la vista cenital: segmentación y conteo de puntos de cada mitad.

Visión clásica: umbral + contornos. Las fichas pegadas se separan con tres métodos en
cascada (costura en la máscara cruda, esquina interior, watershed).
"""
from dataclasses import dataclass

import cv2
import numpy as np

import config

SIZE_TOL = 0.25                 # desviación de tamaño aceptada (fracción del nominal)
SHORT_MAX = 1.40                # el lado corto puede verse 40 % más ancho: la cara lateral se ve,
                                # más cerca de los bordes
ASPECT_MIN = 1.5                # largo/corto de una ficha = 2; un ArUco = 1
EDGE_MARGIN = 0.04              # borde lateral ignorado de cada mitad (fracción del ancho)
BAR_MARGIN = 0.10               # franja ignorada junto a la barra central
DARK_FRACTION = 0.55            # oscuro si gris < esto * brillo del marfil (pct. 90)
PIP_AREA_MIN, PIP_AREA_MAX = 0.012, 0.15   # área del punto relativa a (ancho)^2
PIP_ELONGATION_MAX = 2.5        # los puntos son redondos; la barra es alargada
MAX_PIPS = 6
EMPTY_GRAY = 120                # más claro = algo sobre la mesa (la mesa da ~50-60)


DOWN = (0.0, 1.0)               # pista de eje para detect(): pool vertical
RIGHT = (1.0, 0.0)              # juego horizontal


@dataclass
class Tile:
    center_px: tuple[float, float]   # centro de la cara superior (en la barra), px de la vista
    axis: tuple[float, float]        # eje largo unitario, de A a B (sigue la pista)
    box: np.ndarray                  # 4 esquinas (px de la vista)
    values: tuple[int, int]          # (A, B): A = primera mitad según la pista (arriba/izquierda)
    ok: bool                         # False si una mitad muestra más de 6 puntos


def detect(view_img: np.ndarray, hint: tuple[float, float] = DOWN) -> list[Tile]:
    """Fichas completas en una vista cenital. `hint`: hacia dónde apunta A → B."""
    k = config.WARP_PX_PER_MM
    short_mm, long_mm = config.DOMINO_SIZE_MM
    gray = cv2.GaussianBlur(cv2.cvtColor(view_img, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    _, raw = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    mask = cv2.morphologyEx(raw, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))   # rellena puntos y barra
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))   # quita ruido
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    tiles = []
    for c in contours:
        boxes = _tile_boxes(cv2.minAreaRect(c), mask)
        if not boxes:  # ni una ficha ni una fila: quizá fichas pegadas de lado o en L
            boxes = (_split_touching(c, raw) or _split_at_corner(c, raw.shape)
                     or _split_watershed(c, raw.shape))
        for box in boxes:
            strip, axis, top = _strip(view_img, box, hint)
            bar = _find_bar(strip)
            half_len = round(long_mm * k / 2)
            m = round(half_len * BAR_MARGIN)
            upper = strip[max(bar - half_len, 0): bar - m]
            lower = strip[bar + m: bar + half_len]
            a, b = _count_pips(upper), _count_pips(lower)
            center = top + axis * bar
            tiles.append(Tile(
                center_px=(float(center[0]), float(center[1])),
                axis=(float(axis[0]), float(axis[1])),
                box=box,
                values=(min(a, MAX_PIPS), min(b, MAX_PIPS)),
                ok=a <= MAX_PIPS and b <= MAX_PIPS,
            ))
    return tiles


def bright_blobs(view_img: np.ndarray, min_area_mm2: float = 150.0) -> int:
    """Manchas claras (fichas, papel...) mayores que min_area_mm2.

    Se ignoran las que tocan el borde superior: en la vista del juego limita con el pool y
    una ficha del pool puede asomar. Umbral fijo: en una zona vacía Otsu partiría el ruido.
    """
    k = config.WARP_PX_PER_MM
    gray = cv2.GaussianBlur(cv2.cvtColor(view_img, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    _, _, stats, _ = cv2.connectedComponentsWithStats((gray > EMPTY_GRAY).astype(np.uint8))
    stats = stats[1:]
    big = stats[:, cv2.CC_STAT_AREA] / (k * k) > min_area_mm2
    off_top = stats[:, cv2.CC_STAT_TOP] > 0
    return int(np.sum(big & off_top))


def _tile_sized(short: float, long: float) -> bool:
    """Mancha (mm) con tamaño y proporción de una ficha."""
    short_mm, long_mm = config.DOMINO_SIZE_MM
    return (1 - SIZE_TOL <= short / short_mm <= SHORT_MAX
            and 1 - SIZE_TOL < long / long_mm < 1 + 2 * SIZE_TOL
            and long / short >= ASPECT_MIN)


def _split_touching(contour: np.ndarray, raw: np.ndarray) -> list[np.ndarray]:
    """Fichas pegadas en cualquier disposición, desde la máscara antes del cierre.

    El cierre también rellena la costura oscura entre dos fichas; la máscara cruda la
    conserva, así cada ficha es su propia componente.
    """
    region = np.zeros_like(raw)
    cv2.drawContours(region, [contour], -1, 255, cv2.FILLED)
    parts = cv2.morphologyEx(cv2.bitwise_and(raw, region), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    found, _ = cv2.findContours(parts, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    k = config.WARP_PX_PER_MM
    boxes = []
    for part in found:
        rect = cv2.minAreaRect(part)
        short, long = sorted(v / k for v in rect[1])
        if _tile_sized(short, long):
            boxes.append(cv2.boxPoints(rect))
    return boxes


def _split_at_corner(contour: np.ndarray, shape) -> list[np.ndarray]:
    """Dos fichas en L o T: corta desde la esquina interior siguiendo uno de sus bordes.

    La esquina cóncava es donde se juntan; la costura sigue uno de los dos bordes que
    llegan ahí. Se prueban ambos cortes.
    """
    k = config.WARP_PX_PER_MM
    blob = np.zeros(shape, np.uint8)
    cv2.drawContours(blob, [contour], -1, 255, cv2.FILLED)
    found, _ = cv2.findContours(blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    outline = max(found, key=cv2.contourArea)
    try:
        hull = cv2.convexHull(outline, returnPoints=False)
        defects = cv2.convexityDefects(outline, hull)
    except cv2.error:                         # contorno que se cruza a sí mismo
        return []
    if defects is None or len(defects) == 0:
        return []
    _, _, corner_index, depth = max(defects.reshape(-1, 4), key=lambda d: d[3])
    if depth / 256.0 < 4 * k:                 # menos de 4 mm: no es esquina interior
        return []
    pts = outline[:, 0].astype(np.float64)
    corner = pts[corner_index]
    step = int(8 * k)                         # 8 mm a cada lado por el contorno
    for neighbour in (pts[(corner_index - step) % len(pts)], pts[(corner_index + step) % len(pts)]):
        edge = corner - neighbour
        edge /= max(np.linalg.norm(edge), 1e-6)   # el borde prolongado hacia dentro
        cut = blob.copy()
        end = corner + edge * 80 * k
        cv2.line(cut, tuple(np.int32(corner)), tuple(np.int32(end)), 0, max(2, int(k)))
        parts, _ = cv2.findContours(cut, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        boxes = []
        for part in parts:
            if cv2.contourArea(part) < 0.5 * config.DOMINO_SIZE_MM[0] * config.DOMINO_SIZE_MM[1] * k * k:
                continue
            rect = cv2.minAreaRect(part)
            short, long = sorted(v / k for v in rect[1])
            if _tile_sized(short, long):
                boxes.append(cv2.boxPoints(rect))
        if len(boxes) >= 2:
            return boxes
    return []


def _split_watershed(contour: np.ndarray, shape) -> list[np.ndarray]:
    """Fichas pegadas sin costura visible: watershed desde el núcleo de cada una.

    Lejos de los bordes (transformada de distancia) cada ficha tiene su núcleo; el contacto
    es más angosto que una ficha, así que los núcleos quedan separados.
    """
    x, y, w, h = cv2.boundingRect(contour)
    if x <= 1 or y <= 1 or x + w >= shape[1] - 1 or y + h >= shape[0] - 1:
        return []                             # cortada por el borde: papel o rieles, no fichas
    blob = np.zeros(shape, np.uint8)
    cv2.drawContours(blob, [contour], -1, 255, cv2.FILLED)
    dist = cv2.distanceTransform(blob, cv2.DIST_L2, 5)
    for fraction in (0.7, 0.6, 0.5):
        core = (dist > fraction * dist.max()).astype(np.uint8)
        count, markers = cv2.connectedComponents(core)
        if count - 1 >= 2:
            break
    else:
        return []
    markers = markers + 1                     # 1 = fondo, 2.. = un núcleo cada uno
    markers[(blob > 0) & (core == 0)] = 0     # lo decide el watershed
    regions = cv2.watershed(cv2.cvtColor(blob, cv2.COLOR_GRAY2BGR), markers.astype(np.int32))
    k = config.WARP_PX_PER_MM
    boxes = []
    for label in range(2, count + 1):
        part = ((regions == label) & (blob > 0)).astype(np.uint8)
        found, _ = cv2.findContours(part, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not found:
            continue
        rect = cv2.minAreaRect(max(found, key=cv2.contourArea))
        short, long = sorted(v / k for v in rect[1])
        if _tile_sized(short, long):
            boxes.append(cv2.boxPoints(rect))
    return boxes if len(boxes) >= 2 else []   # una sola "ficha" de una mancha no es fiable


def _tile_boxes(rect, mask: np.ndarray) -> list[np.ndarray]:
    """Esquinas de las fichas de una mancha: una, o n pegadas punta con punta (fila del juego).

    Se corta en n partes iguales a lo largo y cada parte se reajusta sobre la máscara, así
    las fichas algo desalineadas tienen su propia caja.
    """
    k = config.WARP_PX_PER_MM
    short_mm, long_mm = config.DOMINO_SIZE_MM
    w, h = rect[1]
    short, long = sorted((w / k, h / k))
    n = max(1, round(long / long_mm))
    # la mancha puede incluir la cara lateral: se permite más larga
    if not 1 - SIZE_TOL < long / (n * long_mm) < 1 + 2 * SIZE_TOL / n:
        return []
    if n == 1:
        return [cv2.boxPoints(rect)] if _tile_sized(short, long) else []
    if short / short_mm > 1 + 2 * SIZE_TOL:          # más ancha que una fila desalineada
        return []

    box = cv2.boxPoints(rect)
    e1, e2 = box[1] - box[0], box[2] - box[1]
    if np.linalg.norm(e1) >= np.linalg.norm(e2):
        corner, axis, side = box[0], e1, e2          # box[0] → box[1] a lo largo, → box[3] a lo ancho
    else:
        corner, axis, side = box[1], e2, -e1         # box[1] → box[2] a lo largo, → box[0] a lo ancho
    boxes = []
    for i in range(n):
        part = np.int32([corner + axis * i / n, corner + axis * (i + 1) / n,
                         corner + axis * (i + 1) / n + side, corner + axis * i / n + side])
        region = np.zeros_like(mask)
        cv2.fillPoly(region, [part], 255)
        found, _ = cv2.findContours(cv2.bitwise_and(mask, region), cv2.RETR_EXTERNAL,
                                    cv2.CHAIN_APPROX_SIMPLE)
        if not found:
            continue
        sub = cv2.minAreaRect(max(found, key=cv2.contourArea))
        sub_short, sub_long = sorted(v / k for v in sub[1])
        if _tile_sized(sub_short, sub_long):
            boxes.append(cv2.boxPoints(sub))
    return boxes


def _strip(img: np.ndarray, box: np.ndarray, hint):
    """Mancha enderezada con el eje largo vertical (1 px = 1 px de la vista).

    Devuelve (strip, axis, top): `axis` sigue a `hint` (mitad A primero); px de la vista
    de la fila r (centrada) = top + axis * r.
    """
    center = box.mean(axis=0)
    e1, e2 = box[1] - box[0], box[2] - box[1]
    if np.linalg.norm(e1) < np.linalg.norm(e2):
        e1, e2 = e2, e1
    length, width = np.linalg.norm(e1), np.linalg.norm(e2)
    axis = e1 / length
    if axis @ np.float64(hint) < 0:
        axis = -axis
    side = np.float64([-axis[1], axis[0]])
    h, w = int(round(length)), int(round(width))
    top = center - axis * length / 2
    src = np.float32([top - side * width / 2, top + side * width / 2,
                      top - side * width / 2 + axis * length])
    dst = np.float32([[0, 0], [w, 0], [0, h]])
    strip = cv2.warpAffine(img, cv2.getAffineTransform(src, dst), (w, h),
                           borderMode=cv2.BORDER_REPLICATE)
    return strip, axis, top


def _find_bar(strip: np.ndarray) -> int:
    """Fila de la barra central: la más oscura (mediana) en el centro de la mancha."""
    gray = cv2.cvtColor(strip, cv2.COLOR_BGR2GRAY).astype(np.float64)
    h, w = gray.shape
    rows = np.median(gray[:, w // 4: 3 * w // 4], axis=1)
    lo, hi = int(h * 0.3), int(h * 0.7)
    return lo + int(np.argmin(rows[lo:hi]))


def _count_pips(half: np.ndarray) -> int:
    """Manchas oscuras redondas en una mitad, sin el borde."""
    gray = cv2.cvtColor(half, cv2.COLOR_BGR2GRAY)
    h, w = gray.shape
    m = round(w * EDGE_MARGIN)
    inner = gray[:, m: w - m]
    dark = (inner < DARK_FRACTION * np.percentile(inner, 90)).astype(np.uint8)
    contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    count = 0
    for c in contours:
        if not PIP_AREA_MIN * w * w <= cv2.contourArea(c) <= PIP_AREA_MAX * w * w:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if x == 0 or x + bw >= inner.shape[1]:     # toca el lado: borde de la ficha o sombra
            continue
        _, (a, b), _ = cv2.minAreaRect(c)
        if max(a, b) / max(min(a, b), 1.0) <= PIP_ELONGATION_MAX:
            count += 1
    return count
