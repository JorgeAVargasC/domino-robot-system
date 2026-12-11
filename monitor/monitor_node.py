"""Monitor web: estado, avisos y entrada manual (puerto 8080).

Escucha los 5 topics del contrato por rosbridge (roslibpy) y los muestra en una página.
Los botones 0-6 y STOP publican en /gesture/command, igual que el nodo de gestos.
Si el monitor se cae, el juego sigue: solo se pierde la entrada manual.

    python monitor/monitor_node.py                        # rosbridge en localhost
    python monitor/monitor_node.py --host 10.172.21.100   # rosbridge en otra laptop
    python monitor/monitor_node.py --demo                 # sin ROS: eventos simulados

API (la usa la página; sirve para probar con curl):
    GET  /api/state     → estado, avisos y última respuesta de visión
    POST /api/command   → {"value": "0".."6" | "STOP"}

STOP es un mensaje al controlador, no sustituye a la seta de emergencia.
"""

import argparse
import json
import math
import sys
import threading
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # raíz del repo: contract/
from contract import topics  # noqa: E402

HTTP_PORT = 8080
PAGE = Path(__file__).parent / "web" / "index.html"

MAX_EVENTS = 200
MAX_REPORT_CHARS = 6000
MAX_TEXT_CHARS = 500         # un nodo roto no debe inflar la página
SIGNAL_LOST_S = 3.5          # /robot/state llega cada 1 s
NUMBER_DEBOUNCE_S = 0.4      # STOP nunca se limita
VALID_COMMANDS = {str(n) for n in range(7)} | {"STOP"}
SIDE_TEXT = {"left": "on the left", "right": "on the right", "center": "in the center"}
HARD_ERRORS = ("ArUco", "camera", "Invalid", "Frame")  # requieren a una persona


def now() -> str:
    return datetime.now().strftime("%H:%M:%S")


class State:
    """Lo que muestra la página. Compartido por los callbacks de ROS y el servidor HTTP."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._events: deque[dict] = deque(maxlen=MAX_EVENTS)
        self._next_id = 1
        self.ros_connected = False
        self.robot_state: str | None = None
        self._robot_seen: float | None = None
        self.last_gesture: dict | None = None
        self.last_number: int | None = None
        self.tiles_placed = 0
        self.last_report: dict | None = None
        self._last_number_sent = 0.0

    def event(self, node: str, level: str, text: str) -> None:
        level = str(level).upper()
        if level not in topics.LEVELS:
            level = "INFO"
        text = str(text)[:MAX_TEXT_CHARS]
        with self._lock:
            self._events.append({"id": self._next_id, "time": now(),
                                 "node": str(node)[:40], "level": level, "text": text})
            self._next_id += 1
            if level == "INFO" and " placed " in text:  # "Tile 6|4 placed on the left"
                self.tiles_placed += 1

    def set_connected(self, connected: bool) -> None:
        with self._lock:
            changed = connected != self.ros_connected
            self.ros_connected = connected
        if changed:
            if connected:
                self.event("monitor", "INFO", "Connected to rosbridge")
            else:
                self.event("monitor", "ERROR", "No connection to rosbridge: retrying")

    def set_robot_state(self, value: str) -> None:
        with self._lock:
            self.robot_state = str(value).strip().upper()[:30]
            self._robot_seen = time.monotonic()

    def set_gesture(self, value: str) -> None:
        with self._lock:
            self.last_gesture = {"value": str(value)[:20], "time": now()}

    def set_number(self, n: int) -> None:
        with self._lock:
            self.last_number = int(n)

    def set_report(self, text: str) -> None:
        """Nunca falla: un JSON raro no debe tumbar el monitor."""
        summary: dict = {"time": now(), "valid": False}
        try:
            data = json.loads(text)
            if not isinstance(data, dict):
                raise ValueError("not a JSON object")
            summary.update(valid=True, number=data.get("number"), message=None, tile=None,
                           side=None, pick=None, place=None,
                           aruco_error_mm=data.get("aruco_error_mm"))
            if data.get("message"):
                msg = str(data["message"])[:MAX_TEXT_CHARS]
                hard = any(w in msg for w in HARD_ERRORS)
                summary["message"] = {"text": msg, "level": "ERROR" if hard else "WARN"}
            if data.get("found"):
                summary["tile"] = data.get("tile")
                summary["side"] = SIDE_TEXT.get(data.get("side"), data.get("side"))
                for key in ("pick", "place"):
                    pose = data.get(key)
                    if isinstance(pose, dict):  # m y rad → mm y grados
                        summary[key] = {"x_mm": round(float(pose["x"]) * 1000),
                                        "y_mm": round(float(pose["y"]) * 1000),
                                        "yaw_deg": round(math.degrees(float(pose["yaw"])))}
            raw = json.dumps(data, indent=2, ensure_ascii=False)
        except (ValueError, TypeError, KeyError) as e:
            summary["error"] = f"Invalid JSON: {e}"
            raw = str(text)
        summary["raw"] = raw[:MAX_REPORT_CHARS]
        with self._lock:
            self.last_report = summary
            if summary.get("valid") and isinstance(summary.get("number"), int):
                self.last_number = summary["number"]

    def allow_number(self) -> bool:
        with self._lock:
            t = time.monotonic()
            if t - self._last_number_sent < NUMBER_DEBOUNCE_S:
                return False
            self._last_number_sent = t
            return True

    def snapshot(self) -> dict:
        with self._lock:
            age = None if self._robot_seen is None else time.monotonic() - self._robot_seen
            return {
                "ros_connected": self.ros_connected,
                "robot": {"state": self.robot_state,
                          "has_signal": age is not None and age <= SIGNAL_LOST_S},
                "last_gesture": self.last_gesture,
                "last_number": self.last_number,
                "tiles_placed": self.tiles_placed,
                "report": self.last_report,
                "events": list(self._events),
            }


class RosBridge:
    def __init__(self, state: State, host: str, port: int) -> None:
        import roslibpy  # aquí: --demo funciona sin roslibpy

        self.state = state
        self.host, self.port = host, port
        self._roslibpy = roslibpy
        self.ros = roslibpy.Ros(host=host, port=port)
        self._command = roslibpy.Topic(self.ros, topics.GESTURE_COMMAND, topics.STRING)
        self._subscriptions = []

    def start(self) -> None:
        try:
            self.ros.run(timeout=10)
        except Exception as e:
            raise SystemExit(f"Cannot connect to rosbridge at {self.host}:{self.port} ({e}). "
                             "Is the container up (robot/start.sh)? Without ROS: --demo")
        self._command.advertise()
        for name, kind, callback in (
            (topics.SYSTEM_STATUS, topics.STRING, self._on_status),
            (topics.ROBOT_STATE, topics.STRING, lambda m: self.state.set_robot_state(m["data"])),
            (topics.DOMINO_REPORT, topics.STRING, lambda m: self.state.set_report(m["data"])),
            (topics.DOMINO_REQUEST, topics.INT8, lambda m: self.state.set_number(m["data"])),
            (topics.GESTURE_COMMAND, topics.STRING, lambda m: self.state.set_gesture(m["data"])),
        ):
            topic = self._roslibpy.Topic(self.ros, name, kind)
            topic.subscribe(self._safe(callback))
            self._subscriptions.append(topic)
        self.state.set_connected(self.ros.is_connected)
        self.state.event("monitor", "INFO", "Node ready")

    def _safe(self, callback):
        """Un mensaje mal formado no debe tumbar el hilo de roslibpy."""
        def wrapper(msg):
            try:
                callback(msg)
            except Exception as e:  # noqa: BLE001
                self.state.event("monitor", "WARN", f"Message ignored: {e!r}")
        return wrapper

    def _on_status(self, msg: dict) -> None:
        text = msg["data"]
        try:
            d = json.loads(text)
            if not isinstance(d, dict):
                raise ValueError
            self.state.event(d.get("node", "?"), d.get("level", "INFO"), d.get("text", text))
        except ValueError:
            self.state.event("?", "INFO", text)

    def publish(self, value: str) -> None:
        if not self.ros.is_connected:
            raise ConnectionError("no connection to rosbridge")
        self._command.publish(self._roslibpy.Message({"data": value}))

    def watch(self) -> None:
        self.state.set_connected(self.ros.is_connected)  # roslibpy se reconecta solo

    def close(self) -> None:
        for topic in self._subscriptions:
            topic.unsubscribe()
        self.ros.terminate()


# Respuesta real de tile-vision con assets/lab-2026-12-03.jpg y N = 4
SAMPLE_REPORT = {
    "number": 4, "found": True, "tile": [1, 4], "side": "right",
    "pick": {"x": -0.3124, "y": 0.196, "yaw": 1.5057, "grasp": "across", "open_mm": 100.0},
    "place": {"x": -0.4127, "y": 0.3182, "yaw": -0.0109, "release_mm": 44.1},
    "aruco_error_mm": 3.0, "message": None,
}
DEMO_FAILURES = {
    0: ("ERROR", "Only ArUco [0] visible, need 2 of [0, 1, 2]"),
    5: ("WARN", "Number 5 not found at the ends of the game"),
    6: ("WARN", "No tile with number 6 in the pool"),
}


class DemoBridge:
    """Imita gestos, controlador y visión con los mismos avisos que el sistema real."""

    def __init__(self, state: State) -> None:
        self.state = state
        self._busy = False
        self._stop = threading.Event()

    def start(self) -> None:
        self.state.set_connected(True)
        self.state.event("monitor", "INFO", "Demo mode: simulated events, no ROS")
        self.state.event("controller", "INFO", "Node ready")
        self.state.set_robot_state("READY")
        threading.Thread(target=self._heartbeat, daemon=True).start()

    def _heartbeat(self) -> None:
        while not self._stop.wait(1.0):
            self.state.set_robot_state(self.state.robot_state or "READY")

    def publish(self, value: str) -> None:
        self.state.set_gesture(value)
        if value == "STOP":
            self.state.event("controller", "INFO", "STOP received: finishing the current move and going home")
            return
        if self._busy:
            return
        self._busy = True
        threading.Thread(target=self._turn, args=(int(value),), daemon=True).start()

    def _turn(self, n: int) -> None:
        try:
            self.state.set_number(n)
            self.state.set_robot_state("BUSY")
            time.sleep(1.0)
            failure = DEMO_FAILURES.get(n)
            if failure:
                level, text = failure
                self.state.set_report(json.dumps({
                    "number": n, "found": False, "tile": None, "pick": None,
                    "aruco_error_mm": None, "message": text}))
                self.state.event("controller", level, text)
                return
            self.state.set_report(json.dumps({**SAMPLE_REPORT, "number": n, "tile": [1, n]}))
            time.sleep(2.0)
            self.state.event("controller", "INFO", f"Tile 1|{n} placed on the right")
        finally:
            self.state.set_robot_state("READY")
            self._busy = False

    def watch(self) -> None:
        pass

    def close(self) -> None:
        self._stop.set()


def make_server(state: State, bridge, bind: str, port: int) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        server_version = "MonitorNode"

        def log_message(self, *args) -> None:
            pass

        def _send(self, code: int, body: bytes, kind: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code: int, data: dict) -> None:
            self._send(code, json.dumps(data, ensure_ascii=False).encode(),
                       "application/json; charset=utf-8")

        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                try:
                    self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
                except OSError:
                    self._send(500, f"Missing {PAGE}".encode(), "text/plain; charset=utf-8")
            elif path == "/api/state":
                self._json(200, state.snapshot())
            else:
                self._send(404, b"Not found", "text/plain; charset=utf-8")

        def do_POST(self) -> None:  # noqa: N802
            if self.path.split("?", 1)[0] != "/api/command":
                return self._send(404, b"Not found", "text/plain; charset=utf-8")
            if not self.headers.get("Content-Type", "").startswith("application/json"):
                return self._json(415, {"ok": False, "error": "Content-Type must be application/json"})
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 1024:
                    raise ValueError
                value = str(json.loads(self.rfile.read(length)).get("value", "")).strip().upper()
            except (ValueError, AttributeError):
                return self._json(400, {"ok": False, "error": 'Expected {"value": "0".."6" | "STOP"}'})
            if value not in VALID_COMMANDS:
                return self._json(400, {"ok": False, "error": f"Invalid command: {value[:20]!r} (0-6 or STOP)"})
            if value != "STOP" and not state.allow_number():
                return self._json(429, {"ok": False, "error": "Too fast, wait a moment"})
            try:
                bridge.publish(value)
            except ConnectionError as e:
                state.event("monitor", "ERROR", f"Could not send {value}: {e}")
                return self._json(503, {"ok": False, "error": str(e)})
            state.event("monitor", "INFO", f"Command {value} sent from the web")
            self._json(200, {"ok": True, "value": value})

    return ThreadingHTTPServer((bind, port), Handler)


def main() -> None:
    parser = argparse.ArgumentParser(description="Web monitor for the domino robot")
    parser.add_argument("--host", default="localhost", help="IP of the machine running rosbridge")
    parser.add_argument("--rosbridge-port", type=int, default=topics.ROSBRIDGE_PORT)
    parser.add_argument("--port", type=int, default=HTTP_PORT, help="web page port")
    parser.add_argument("--bind", default="0.0.0.0", help="127.0.0.1 = only this laptop")
    parser.add_argument("--demo", action="store_true", help="no ROS: simulated events")
    args = parser.parse_args()

    state = State()
    bridge = DemoBridge(state) if args.demo else RosBridge(state, args.host, args.rosbridge_port)
    bridge.start()
    try:
        server = make_server(state, bridge, args.bind, args.port)
    except OSError as e:
        bridge.close()
        raise SystemExit(f"Cannot open port {args.port}: {e}")

    where = "localhost" if args.bind in ("0.0.0.0", "") else args.bind
    source = "demo mode" if args.demo else f"rosbridge {args.host}:{args.rosbridge_port}"
    print(f"Monitor at http://{where}:{args.port} ({source}), Ctrl+C to quit")

    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        while True:
            time.sleep(1)
            bridge.watch()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        bridge.close()


if __name__ == "__main__":
    main()
