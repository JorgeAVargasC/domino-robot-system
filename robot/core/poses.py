"""Poses y calibración del robot 206. Articulaciones en rad, orden ARM_JOINTS."""

from math import pi

# Brazo de pie: fuera de la vista de la cámara (no tapa los ArUco)
HOME_JOINTS = [0.0, -pi / 2, 0.0, -pi / 2, 0.0, 0.0]
# Herramienta hacia abajo sobre la mesa: inicio y fin de cada recoger-colocar
DOMINO_BASE_JOINTS = [0.0, -pi / 2, -pi / 2, -pi / 2, pi / 2, 0.0]

# Altura de tool0 (m) con las puntas de los dedos a media altura de la ficha. Medida 2026-12-09
GRASP_Z_M = 0.225
PLACE_EXTRA_Z_M = 0.002    # suelta un poco más alto para no empujar la ficha contra la mesa
ALONG_EXTRA_Z_M = -0.002   # agarre por los extremos cortos: las puntas tocan más abajo
APPROACH_HEIGHT_M = 0.03   # altura sobre la ficha antes de bajar

# Corrección constante sobre x, y de visión (m): dedos centrados (--where) menos lo que dio visión
OFFSET_X_M = -0.008
OFFSET_Y_M = -0.014
YAW_OFFSET_RAD = 0.0
MAX_REACH_M = 0.60  # filtro rápido; el chequeo real es la IK de MoveIt
