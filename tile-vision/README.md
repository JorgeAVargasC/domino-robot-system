# tile-vision

Visión de fichas: llega un número N (0-6), se toma una foto de la mesa y se responde **qué ficha del pool agarrar, cómo y dónde dejarla en el juego**, en el marco del robot. Solo visión clásica (OpenCV). Contrato de la respuesta en [`contract/topics.md`](../contract/topics.md).

## Flujo

1. **Mesa**: con los ArUco 0, 1 y 2 (centros medidos con el robot) se calcula una homografía imagen → mesa en mm del robot. Solo se corrigen puntos con la lente, nunca la imagen entera.
2. **Vistas**: vista cenital de la zona del juego y de la del pool a 3 px/mm.
3. **Fichas**: Otsu + contornos; se aceptan manchas del tamaño de una ficha. Las fichas pegadas se separan en cascada: costura en la máscara cruda, corte desde la esquina interior (L o T) y watershed.
4. **Puntos**: cada ficha se endereza, se ubica la barra central (fila más oscura) y se cuentan las manchas oscuras y redondas de cada mitad.
5. **Juego**: si está vacío, la ficha va a `GAME_START_ROBOT_MM`. Si no, N debe estar en la mitad exterior de una ficha de un extremo; si está en los dos, gana el lugar más cercano al robot.
6. **Pool**: la ficha con N más cercana a la base, dentro del alcance y con espacio para la pinza (`across` si cabe, si no `along`).

## Archivos

| Archivo | Qué hace |
|---|---|
| `config.py` | Todo lo medido a mano: ArUco, zonas, alcance, pinza, cámara |
| `geometry.py` | ArUco → homografía → vistas cenitales; paralaje por la altura de la ficha |
| `tiles.py` | Segmentación, separación de fichas pegadas y conteo de puntos |
| `gripper.py` | Espacio libre alrededor de cada ficha para los dedos |
| `pick.py` | `find_pick(frame, n)`; CLI para probar con fotos |
| `node.py` | Nodo por rosbridge: escucha el número y publica el JSON |
| `preview.py` | Ventana en vivo: ArUco, fichas leídas y si el número elegido está en el pool |

## Uso

Desde la raíz del repo, en Windows con Git Bash (WSL no ve la cámara).

Instalar:

```bash
python -m venv tile-vision/.venv
```

```bash
tile-vision/.venv/Scripts/python -m pip install -r tile-vision/requirements.txt
```

Con una foto, sin cámara ni ROS (`--debug` guarda las vistas con las lecturas):

```bash
tile-vision/.venv/Scripts/python tile-vision/pick.py --image tile-vision/assets/lab-2026-12-10.jpg --number 2 --debug tile-vision/output/debug.png
```

Vista en vivo de la cámara con lo que se detecta (1-6 elige número, TAB cambia de vista, ESC sale):

```bash
tile-vision/.venv/Scripts/python tile-vision/preview.py
```

Nodo real (rosbridge corre en el contenedor del robot, puerto 9090):

```bash
tile-vision/.venv/Scripts/python tile-vision/node.py --save tile-vision/output/trials
```

Nodo sin cámara, contra el rosbridge de otra laptop:

```bash
tile-vision/.venv/Scripts/python tile-vision/node.py --host <IP-laptop-robot> --image tile-vision/assets/lab-2026-12-10.jpg
```

Probar sin el controlador: pedir un número y ver la respuesta.

```bash
robot/ros.sh ros2 topic pub --once /domino/request std_msgs/msg/Int8 "{data: 2}"
```

```bash
robot/ros.sh ros2 topic echo /domino/report
```

## Calibración

| Qué | Dónde | Cómo |
|---|---|---|
| Centros de los ArUco | `ARUCO_ROBOT_MM` | Puntas de los dedos sobre cada marcador, `robot/moves/where.py`, corregir la inclinación |
| Separación al colocar | `PLACE_GAP_MM` | Si la ficha empuja la fila, subir; si queda hueco, bajar |
| Huella de los dedos | `FINGER_PAD_MM` | Medir la punta de la RG2 (hoy estimada) |
| Lente | `config/camera-1920x1080.yaml` | Repetir con el tablero también en las esquinas si el error ArUco pasa de ~5 mm |
