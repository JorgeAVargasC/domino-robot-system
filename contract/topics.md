# Contrato entre nodos

Cinco topics, todos `std_msgs`, sin mensajes propios ni servicios. Los nombres viven en [`topics.py`](topics.py); este archivo explica qué viaja en cada uno.

| Topic | Tipo | Publica | Escucha | Cuándo |
|---|---|---|---|---|
| `/gesture/command` | `String` | gesture-vision, monitor | robot, monitor | Una vez por gesto confirmado o botón pulsado |
| `/domino/request` | `Int8` | robot | tile-vision, monitor | Al empezar un turno, con el brazo en home |
| `/domino/report` | `String` (JSON) | tile-vision | robot, monitor | Una respuesta por petición |
| `/robot/state` | `String` | robot | monitor, gesture-vision | Cada 1 s y al cambiar |
| `/system/status` | `String` (JSON) | robot, gesture-vision, monitor | monitor | Cuando pasa algo que una persona debe ver |

El robot es el único que mueve el brazo y el único que habla con visión. Gestos y visión nunca se hablan entre ellos.

## `/gesture/command`

`"0"` a `"6"` (gesture-vision y monitor) o `"STOP"` (solo monitor). Con el robot en `BUSY` los números se ignoran; `STOP` siempre se atiende (termina el movimiento actual y vuelve a home).

## `/domino/request`

El número pedido, 0-6.

## `/domino/report`

```json
{
  "number": 4,
  "found": true,
  "tile": [1, 4],
  "side": "right",
  "pick":  {"x": -0.3124, "y": 0.1960, "yaw": 1.5057, "grasp": "across", "open_mm": 100.0},
  "place": {"x": -0.4127, "y": 0.3182, "yaw": -0.0109, "release_mm": 40.1},
  "aruco_error_mm": 3.0,
  "message": null
}
```

| Campo | Qué es |
|---|---|
| `number` | el número pedido; el robot descarta respuestas a otro número |
| `found` | `true` si hay movimiento: N en un extremo del juego (o juego vacío) y una ficha con N alcanzable y con espacio para la pinza |
| `tile` | valores de la ficha del pool `[A, B]` |
| `side` | dónde se coloca, visto desde la cámara: `left`, `right` o `center` (juego vacío) |
| `pick.x`, `pick.y` | centro de la ficha a recoger, m, marco `world` (= `base_link` en el 206) |
| `pick.yaw` | dirección de la mitad con N ahora, rad en [−π, π) |
| `pick.grasp` | `across` (dedos en los lados largos) o `along` (en los extremos cortos) |
| `pick.open_mm` | apertura de la pinza antes de bajar, sin tocar a las vecinas |
| `place.x`, `place.y` | centro del lugar donde va la ficha |
| `place.yaw` | dirección que debe tener la mitad con N al soltarla |
| `place.release_mm` | apertura al soltar, para no golpear la fila |
| `aruco_error_mm` | error RMS de los ArUco; por encima de ~5 mm hay que recalibrar |
| `message` | `null` si hay movimiento; si no, el motivo en inglés |

`z` no viaja: la mesa es plana y la altura de agarre es una constante del robot (`robot/core/poses.py`).

Mensajes posibles en `message`:

| Texto | Nivel en el monitor |
|---|---|
| `Only ArUco [...] visible, need 2 of [0, 1, 2]` | ERROR |
| `Table camera not available` | ERROR |
| `Invalid number N (must be 0-6)` | ERROR |
| `Number N not found at the ends of the game` | WARN |
| `Number N is at an end of the game the robot cannot reach` | WARN |
| `Game row not recognized (tiles touching or out of the zone?)` | WARN |
| `No tile with number N in the pool` | WARN |
| `The tiles with number N in the pool are out of the robot's reach` | WARN |
| `No tile with number N in the pool has room for the gripper` | WARN |

## `/robot/state`

`READY` (acepta un número) o `BUSY` (en un turno). Si deja de llegar más de ~3 s, el controlador está caído.

## `/system/status`

```json
{"node": "controller", "level": "INFO", "text": "Tile 1|4 placed on the right"}
```

| Campo | Valor |
|---|---|
| `node` | `controller`, `gesture`, `monitor` |
| `level` | `INFO` (normal), `WARN` (el juego sigue, hay que repetir), `ERROR` (una persona debe intervenir) |
| `text` | frase corta en inglés, ≤ 100 caracteres |

Un aviso por evento, nunca por frame. Los `WARN` que se repiten, con límite de frecuencia.
