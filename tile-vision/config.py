"""Constantes del nodo: todo lo medido a mano vive aquí.

Marcos:
  - imagen: px de la cámara (1920x1080).
  - robot: base del UR3e ("world" = "base_link" en el 206). mm aquí, m en el JSON de salida.
  - mesa: el marco robot reflejado en x, (-x, y), para que se vea como la imagen. Solo interno.
"""

# --- Cámara ---
CAMERA_NAME = "HD USB Camera"            # se busca por nombre en Windows; si no, --cam
CAMERA_RESOLUTION = (1920, 1080)
CAMERA_EXPOSURE = -3                     # None = automática
CAMERA_GAIN = 48
CAMERA_CALIBRATION_FILE = "config/camera-1920x1080.yaml"   # K y D (formato ost.yaml)
STALE_FRAMES = 5                         # cuadros viejos del buffer que se descartan

# --- ArUco ---
ARUCO_DICT = "DICT_4X4_50"
ARUCO_SIZE_MM = 80.0
MIN_ARUCO_VISIBLE = 2
MAX_ARUCO_ERROR_MM = 5.0                 # por encima: calibración de lente o ArUco mal

# Centro de cada ArUco en el marco robot (mm): puntas de los dedos sobre cada marcador,
# leído con robot/moves/where.py y corregido por la inclinación de la herramienta (206, 2026-12-10).
# El marcador 3 queda fuera de alcance y no se usa.
ARUCO_ROBOT_MM = {
    0: (33.1, 149.3),
    1: (-501.8, 157.6),
    2: (35.3, 444.1),
}

# --- Fichas ---
DOMINO_SIZE_MM = (24.1, 48.5)            # (corto, largo)
DOMINO_THICKNESS_MM = 9.0

# Zonas en el marco robot (mm): (x_min, y_min, x_max, y_max). Solo se buscan fichas aquí
POOL_ZONE_ROBOT_MM = (-480.0, 90.0, -30.0, 290.0)     # fichas sueltas, verticales
GAME_ZONE_ROBOT_MM = (-550.0, 290.0, 100.0, 380.0)  # fila del juego, horizontales (y > 380 toca los papeles ArUco)
ZONE_OVERLAP_MM = 30.0  # cada vista entra esto en la otra: una ficha que cruza el límite se lee entera
PLACE_GAP_MM = 10.0              # separación entre la ficha del extremo y la nueva
# A la derecha de la cámara (x robot más negativo) el robot es menos preciso: desde
# PLACE_GAP_FROM_X_MM la separación crece PLACE_GAP_GROWTH_MM cada 100 mm.
PLACE_GAP_FROM_X_MM = -200.0
PLACE_GAP_GROWTH_MM = 0.0      # 0 desde la recalibración del 2026-12-10
GAME_START_ROBOT_MM = (-160.0, 320.0)  # primera ficha con el juego vacío
# Distancia al eje de la base (mm) donde puede agarrar y colocar con la herramienta hacia abajo.
# Fichas o lugares fuera de este rango se descartan.
REACH_MIN_MM = 220.0
REACH_MAX_MM = 520.0
WARP_PX_PER_MM = 3.0                     # resolución de la vista cenital

# --- Pinza RG2: cuánto puede abrir sin tocar a las vecinas ---
GRIPPER_OPEN_MM = 100.0          # máximo de la RG2
FINGER_PAD_MM = (10.0, 25.0)     # huella de una punta: (en la dirección de cierre, transversal). Estimada
OPEN_MARGIN_MM = 10.0           # apertura = ficha + esto a cada lado; más abierto solo mueve los dedos de más
GRIP_MARGIN_MM = 2.0             # espacio libre extra alrededor de la ficha y de cada punta
CLEARANCE_PX_PER_MM = 1.5        # resolución de la vista para buscar vecinas
