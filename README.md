# domino-robot-system

Un UR3e con pinza RG2 juega dominó: un jugador muestra un número con la mano, el robot busca en la mesa una ficha con ese número y la coloca en un extremo del juego.

Proyecto de Robótica + Visión por Computador del MUCSI (Universidad de Deusto, 2026-27).

## Nodos

| Carpeta | Nodo | Dónde corre |
|---|---|---|
| [`robot/`](robot/) | Controlador: único que mueve el brazo | Docker (ROS 2 Jazzy + MoveIt 2) |
| [`tile-vision/`](tile-vision/) | Visión de fichas: número → pose de recoger y colocar | venv, cámara de la mesa |
| [`gesture-vision/`](gesture-vision/) | Visión de gestos: mano → número | venv, cámara de gestos |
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

## Instalación (una vez)

- **`robot/`**: Linux (en Windows, WSL).
- **Nodos de Python** (`tile-vision/`, `gesture-vision/`, `monitor/`): Windows con Git Bash. WSL no ve las cámaras USB.

1. **Robot**: Docker y el `.env` de `robot/` ([`robot/README.md`](robot/README.md)).
2. **Venvs de Python** (Git Bash): uno por nodo, dentro de su carpeta, para que las dependencias no choquen (por ejemplo, MediaPipe en `gesture-vision/` con OpenCV en `tile-vision/`). Desde la raíz del repo:

   ```bash
   python -m venv tile-vision/.venv
   ```

   ```bash
   tile-vision/.venv/Scripts/python -m pip install -r tile-vision/requirements.txt
   ```

   ```bash
   python -m venv monitor/.venv
   ```

   ```bash
   monitor/.venv/Scripts/python -m pip install -r monitor/requirements.txt
   ```

   `gesture-vision/` sigue el mismo patrón ([`gesture-vision/README.md`](gesture-vision/README.md)). En VS Code, *Python: Select Interpreter* elige el venv del nodo en el que estés trabajando.

## Arranque

Cada comando en su terminal, desde la raíz del repo, en este orden. Los de `robot/` en WSL; los de Python en Git Bash:

```bash
robot/start.sh
```

```bash
tile-vision/.venv/Scripts/python tile-vision/node.py --save tile-vision/output/trials
```

```bash
robot/run.sh controller_node.py
```

```bash
monitor/.venv/Scripts/python monitor/monitor_node.py
```

- Robot real: ▶ *Play from beginning* en el pendant cuando el primero diga `You can start planning now!`
- Monitor: `http://localhost:8080`

### Sin robot

`MODE=sim` en `robot/.env` y:

```bash
robot/start.sh
```

```bash
tile-vision/.venv/Scripts/python tile-vision/node.py --image tile-vision/assets/lab-2026-12-10.jpg
```

```bash
robot/run.sh controller_node.py --dry-run
```

```bash
monitor/.venv/Scripts/python monitor/monitor_node.py
```

Solo el monitor, sin nada más: agregar `--demo`.

## Convenciones

- **En inglés:** código, identificadores, nombres de archivos y carpetas, mensajes que ve el usuario (`/system/status`, monitor, `message` de visión) y commits.
- **En español:** comentarios, docstrings y documentación. Comentarios mínimos y técnicos: el porqué, una unidad o una convención; nunca lo que el código ya dice.
- **Nombres:** carpetas y archivos en kebab-case; módulos de Python en snake_case.
- **Fin de línea:** LF en todo el repo (`.gitattributes`); `.editorconfig` para el editor.
- **Excepción:** `robot/ros_workspace/` es código del laboratorio, no sigue estas reglas.
