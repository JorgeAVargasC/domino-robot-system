# domino-robot-system

Un UR3e con pinza RG2 juega dominó: un jugador muestra un número con la mano, el robot busca en la mesa una ficha con ese número y la coloca en un extremo del juego.

Proyecto de Robótica + Visión por Computador del MUCSI (Universidad de Deusto, 2026-27).

## Nodos

| Carpeta | Nodo | Dónde corre |
|---|---|---|
| [`robot/`](robot/) | Controlador: único que mueve el brazo | Docker (ROS 2 Jazzy + MoveIt 2) |
| [`tile-vision/`](tile-vision/) | Visión de fichas: número → pose de recoger y colocar | Windows, venv, cámara de la mesa |
| [`gesture-vision/`](gesture-vision/) | Visión de gestos: mano → número | Windows, cámara de gestos (otro equipo) |
| [`monitor/`](monitor/) | Página web: estado, avisos y botones 0-6 / STOP | Cualquier PC con Python |
| [`contract/`](contract/) | Nombres de los topics y formato de los mensajes | Lo importan todos |

```mermaid
flowchart LR
    G[gesture-vision] -- "/gesture/command" --> R[robot]
    M[monitor] -- "/gesture/command" --> R
    R -- "/domino/request" --> T[tile-vision]
    T -- "/domino/report" --> R
    R -- "/robot/state<br>/system/status" --> M
    G -. "/system/status" .-> M
```

Los nodos de fuera del contenedor hablan con ROS por rosbridge (roslibpy, puerto 9090). Detalle en [`contract/topics.md`](contract/topics.md).

## Arranque

En este orden, con el `.env` de `robot/` configurado ([`robot/README.md`](robot/README.md)):

1. **Contenedor** (WSL, terminal 1): `cd robot && ./start.sh`. Esperar `You can start planning now!`
2. **Teach pendant**: ▶ *Play from beginning* (solo con `MODE=robot`)
3. **Visión de fichas** (PowerShell): `tile-vision/.venv/Scripts/python tile-vision/node.py --save tile-vision/output/trials`
4. **Controlador** (WSL, terminal 2): `cd robot && ./run.sh controller_node.py`
5. **Monitor** (PowerShell): `monitor/.venv/Scripts/python monitor/monitor_node.py` y abrir `http://localhost:8080`
6. **Gestos**: el nodo del otro equipo

Sin robot: `MODE=sim` en `robot/.env`, `tile-vision/node.py --image tile-vision/assets/lab-2026-12-10.jpg` y `controller_node.py --dry-run`. El monitor solo: `monitor_node.py --demo`.

## Entorno de Python (Windows)

Un venv por nodo, dentro de su carpeta: cada uno tiene sus dependencias y no chocan (por ejemplo, MediaPipe en `gesture-vision/` con OpenCV en `tile-vision/`). Desde la raíz del repo:

```bash
python -m venv tile-vision/.venv
tile-vision/.venv/Scripts/pip install -r tile-vision/requirements.txt

python -m venv monitor/.venv
monitor/.venv/Scripts/pip install -r monitor/requirements.txt
```

`gesture-vision/` sigue el mismo patrón con su propio `requirements.txt`. En VS Code, *Python: Select Interpreter* elige el venv del nodo en el que estés trabajando.

## Convenciones

- **En inglés:** código, identificadores, nombres de archivos y carpetas, mensajes que ve el usuario (`/system/status`, monitor, `message` de visión) y commits.
- **En español:** comentarios, docstrings y documentación. Comentarios mínimos y técnicos: el porqué, una unidad o una convención; nunca lo que el código ya dice.
- **Nombres:** carpetas y archivos en kebab-case; módulos de Python en snake_case.
- **Fin de línea:** LF en todo el repo (`.gitattributes`); `.editorconfig` para el editor.
- **Excepción:** `robot/ros_workspace/` es código del laboratorio, no sigue estas reglas.
