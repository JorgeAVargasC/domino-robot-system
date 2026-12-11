# robot

Nodo controlador del juego y movimientos sueltos del UR3e 206 + RG2, con ROS 2 Jazzy y MoveIt 2 en Docker.

- Un solo contenedor: driver + MoveIt + RViz + rosbridge (puerto 9090 para los nodos de fuera)
- RViz se abre como ventana de Windows (WSLg) y usa la GPU
- Mac y Linux nativo: ver `COMPOSE_FILE` en `.env.example`

## Contenido

1. [Requisitos](#requisitos)
2. [Código](#código)
3. [Modo simulación](#modo-simulación)
4. [Modo real](#modo-real)
5. [Notas](#notas)

## Requisitos

- Windows 11 con WSLg (`ls /mnt/wslg` en WSL debe listar archivos)
- Docker Desktop abierto (*Engine running*) con integración WSL
- Terminal **WSL** en esta carpeta
- Archivo `.env` creado:

  ```bash
  cp .env.example .env
  ```

| Variable | Valores |
|---|---|
| `MODE` | `sim` · `robot` |
| `ROBOT_ID` | `206` (obligatoria) |
| `HOST_IP` | Tu IP del lab (obligatoria en `robot`) |
| `RVIZ` | `true` · `false` (abrir RViz) |

Para ver tu IP del lab, en **WSL** (en PowerShell sería `ipconfig | findstr 10.172.21`):

```bash
ipconfig.exe | grep -a 10.172.21
```

> [!IMPORTANT]
> Si cambias el `.env`, vuelve a correr `./start.sh` para aplicar los cambios.

---

## Código

| Ruta | Qué es |
|---|---|
| `controller_node.py` | Nodo del juego: escucha `/gesture/command` y juega turnos completos |
| `moves/` | Movimientos sueltos para probar o recuperar el robot, uno por archivo |
| `core/` | Piezas compartidas: brazo (`arm.py`), pinza, poses y calibración (`poses.py`), turno (`pick_and_place.py`) |

Con `./start.sh` levantado:

Nodo del juego:

```bash
./run.sh controller_node.py
```

Sin mover el brazo:

```bash
./run.sh controller_node.py --dry-run
```

Brazo de pie:

```bash
./run.sh moves/go_home.py
```

Herramienta hacia abajo sobre la mesa:

```bash
./run.sh moves/go_domino_base.py
```

Abrir a 60 mm (sin número: 100):

```bash
./run.sh moves/open_gripper.py 60
```

Cerrar la pinza:

```bash
./run.sh moves/close_gripper.py
```

Pose de tool0 (para calibrar):

```bash
./run.sh moves/where.py
```

Un turno a mano: pide el 4 a visión:

```bash
./run.sh moves/pick_tile.py 4
```

Solo imprime las poses:

```bash
./run.sh moves/pick_tile.py 4 --dry-run
```

El contenedor monta el repo completo en `/repo`, así que el código de `robot/` y `contract/` se edita en Windows y se corre sin reconstruir nada.

- Para mandar comandos de ROS al contenedor (sin argumentos abre una shell con ROS cargado):

  ```bash
  ./ros.sh ros2 topic list
  ```

  ```bash
  ./ros.sh ros2 topic echo /joint_states
  ```

  ```bash
  ./ros.sh
  ```


---

## Modo simulación

No necesita la red del laboratorio. El robot no se mueve.

1. En `.env`:

   ```bash
   MODE=sim
   ```

2. **WSL (terminal 1)**: levanta todo y espera `You can start planning now!`. La primera vez construye la imagen y compila el workspace (varios minutos)

   ```bash
   ./start.sh
   ```

3. **RViz** se abre solo como ventana de Windows

4. **WSL (terminal 2)**: el brazo va a home en RViz

   ```bash
   ./run.sh moves/go_home.py
   ```

5. **Fin**:

   ```bash
   ./stop.sh
   ```

---

## Modo real

### Preparación del teach pendant (una sola vez por robot)

1. **Encender**: botón rojo abajo a la izquierda → **ON** → **START**, hasta tener los 5 ✓ → **Exit**

   <img src="images/teach-pendant-1-initialize.jpg" alt="Pantalla de inicialización con los 5 checks" width="500">

2. **Modo de control**: arriba a la derecha, **Local**. Si no ves las pestañas *Program* e *Installation*, cambia también de *Automatic* a **Manual** (puede pedir contraseña)

   <img src="images/teach-pendant-2-local-control.jpg" alt="Menú de modo de control con Local Control" width="500">

3. **External Control**: *Installation → URCaps → External Control*
   - Host IP: tu `HOST_IP`
   - Custom port: `500X1` (206 → `50061`)
   - Guarda: icono de disquete → *Save Installation*
4. **Programa**:
   - *Program → New → Empty Program*
   - Toca `<empty>` → *URCaps* → **External Control** (debe quedar **un solo** nodo)
   - Guarda: icono de disquete → *Save Program As* (por ejemplo `external_control`)

   <img src="images/teach-pendant-3-program-external-control.jpg" alt="Pestaña Program con URCaps → External Control" width="500">


### Cada sesión

1. **Cable** a la red del laboratorio y comprueba tu IP en **WSL**:

   ```bash
   ipconfig.exe | grep -a 10.172.21
   ```

2. **`.env`**:

   ```bash
   MODE=robot
   ROBOT_ID=206
   HOST_IP=10.172.21.x
   ```

3. **Teach pendant**:
   - Enciende el robot (ON → START) y pon el modo **Local**
   - Baja el deslizador **Speed** al 10-20 %
   - Carga el programa: *Open → Program → external_control*
   - Si tu IP cambió, actualízala en *External Control*

4. **WSL (terminal 1)**: levanta todo y espera `You can start planning now!`

   ```bash
   ./start.sh
   ```

5. **Teach pendant**: ▶ → *Play from beginning*. En la terminal 1 debe salir `Robot connected to reverse interface`

   <img src="images/teach-pendant-4-play.jpg" alt="Menú de Play con Play from beginning" width="500">


6. **WSL (terminal 2)**: con el área despejada y alguien en la seta de emergencia

   ```bash
   ./run.sh moves/go_home.py
   ```

   ```bash
   ./run.sh controller_node.py
   ```

7. **Fin**: ⏹ en el teach pendant y luego:

   ```bash
   ./stop.sh
   ```

### Si algo falla

| Mensaje en el teach pendant | Solución |
|---|---|
| `connect_socket_with_retry is not initialized` | Puerto de *External Control* mal: debe ser `500X1` |
| `...external control end at 172.17.x.x...` | `HOST_IP` mal en el `.env`; corrígelo y vuelve a correr `./start.sh` |
| `... connected: False` con tu IP correcta | Abre el firewall de Windows (PowerShell como administrador, ver abajo) |
| El script se queda en `Waiting for MoveIt` | Corre `./start.sh` de nuevo y espera `You can start planning now!` |

Regla del firewall (solo si hace falta):

```powershell
New-NetFirewallRule -DisplayName "UR ROS" -Direction Inbound -Protocol TCP -LocalPort 50059-50062 -Action Allow
```

---

## Notas

- Los avisos `Overrun detected!` en el log son normales: Docker no da tiempo real
- Si cambias el `Dockerfile`, reconstruye la imagen:

  ```bash
  docker compose build
  ```

- Si cambias algo en `ros_workspace/src`, borra `ros_workspace/install` y vuelve a correr `./start.sh` para recompilar
- `ros_workspace/src` contiene los paquetes del laboratorio de Robótica del MUCSI (Universidad de Deusto), con estos ajustes: solo el robot 206, la URL del servidor de la pinza (`rg2_driver`), el tamaño de la ventana de RViz y `kinematics_solver_timeout` en 0.05 s
