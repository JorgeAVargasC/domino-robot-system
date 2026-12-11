# gesture-vision

Nodo de visión de gestos: lee la mano y publica el número. Aquí está lo que el resto del sistema espera de él. Contrato completo en [`contract/topics.md`](../contract/topics.md).

## Qué publicar

**Topic:** `/gesture/command` · **Tipo:** `std_msgs/String` · **Valores:** `"0"`-`"6"`

- **Un mensaje por gesto confirmado** (estable ~1 s), nunca por frame.
- **Para repetir un número**, la mano sale de cuadro o cambia de gesto antes.
- **Con el robot en `BUSY`** los números se ignoran.
- **No publicar `"STOP"`**: solo lo envía el monitor (botón de la web).
- **No publicar en `/domino/request`**: el controlador es quien pide la foto a visión.

## Avisos para el monitor

**Topic:** `/system/status` · **Tipo:** `std_msgs/String` · JSON en `data`:

```json
{"node": "gesture", "level": "WARN", "text": "Gesture not recognized"}
```

| Nivel | Texto | Cuándo |
|---|---|---|
| `INFO` | `Node ready` | Al arrancar, con la cámara abierta |
| `INFO` | `Gesture confirmed: 4` | Justo después de publicar `"4"` |
| `WARN` | `Gesture not recognized` | Mano en cuadro sin gesto válido. **Máximo uno cada 3 s** |
| `WARN` | `Robot busy: gesture 4 ignored` | Opcional: con `/robot/state` = `BUSY` |
| `ERROR` | `Gesture camera not available` | No abre o deja de dar imagen |
| `INFO` | `Gesture camera recovered` | Vuelve a dar imagen tras un `ERROR` |

**Estado del robot** (opcional, recomendado): `/robot/state` (`std_msgs/String`), `READY` o `BUSY` cada 1 s. Sirve para mostrarle al jugador "espera" en vez de confirmar un gesto que se va a ignorar.

## Conexión

Por rosbridge, sin instalar ROS. Venv propio en esta carpeta, con las dependencias en `gesture-vision/requirements.txt` (al menos `roslibpy`):

```bash
python -m venv gesture-vision/.venv
```

```bash
gesture-vision/.venv/bin/python -m pip install -r gesture-vision/requirements.txt
```

En Windows, `.venv\Scripts\python` en vez de `.venv/bin/python`.

```python
import json
import time

import roslibpy

ros = roslibpy.Ros(host="IP-laptop-robot", port=9090)
ros.run()
command = roslibpy.Topic(ros, "/gesture/command", "std_msgs/String")
status = roslibpy.Topic(ros, "/system/status", "std_msgs/String")
command.advertise()
status.advertise()


def notify(level: str, text: str) -> None:
    status.publish(roslibpy.Message({"data": json.dumps({"node": "gesture", "level": level, "text": text})}))


last_warn = 0.0


def not_recognized() -> None:
    global last_warn
    if time.monotonic() - last_warn >= 3.0:
        last_warn = time.monotonic()
        notify("WARN", "Gesture not recognized")


notify("INFO", "Node ready")
command.publish(roslibpy.Message({"data": "4"}))
notify("INFO", "Gesture confirmed: 4")
```

Si el código vive en este repo, las constantes están en `contract/topics.py` (`topics.GESTURE_COMMAND`, `topics.SYSTEM_STATUS`...):

```python
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from contract import topics
```

## Probar

En la laptop del robot, con `robot/start.sh` levantado. Debe salir un mensaje por gesto:

```bash
robot/ros.sh ros2 topic echo /gesture/command
```

Los avisos:

```bash
robot/ros.sh ros2 topic echo /system/status --qos-durability volatile
```

O abrir el monitor (`http://IP-laptop-robot:8080`) y mirar el registro.
