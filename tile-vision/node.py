"""Nodo de visión de fichas por rosbridge (roslibpy): número → pose de recoger y colocar.

    /domino/request (Int8)   ──► foto nueva → find_pick(frame, N)
    /domino/report  (String) ◄── JSON (contract/topics.md)

    python tile-vision/node.py                          # rosbridge en localhost
    python tile-vision/node.py --host 10.172.21.50      # rosbridge en otra laptop
    python tile-vision/node.py --cam 1                  # otro índice de cámara
    python tile-vision/node.py --image tile-vision/assets/lab-2026-12-03.jpg   # sin cámara
    python tile-vision/node.py --save tile-vision/output/trials   # guarda cada foto y su respuesta
"""
import argparse
import json
import os
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")  # MSMF rápido; antes de cv2
import cv2  # noqa: E402
import roslibpy  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # raíz del repo: contract/
import config  # noqa: E402
from contract import topics  # noqa: E402
from pick import find_pick  # noqa: E402


def open_camera(index: int | None) -> cv2.VideoCapture:
    """Cámara de la mesa a CAMERA_RESOLUTION, con exposición fija si está configurada."""
    if index is None:
        index = _camera_index_by_name(config.CAMERA_NAME)
    backend = cv2.CAP_MSMF if os.name == "nt" else cv2.CAP_ANY
    cap = cv2.VideoCapture(index, backend)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAMERA_RESOLUTION[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAMERA_RESOLUTION[1])
    if config.CAMERA_EXPOSURE is not None:
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)              # 0.25 = manual
        cap.set(cv2.CAP_PROP_EXPOSURE, config.CAMERA_EXPOSURE)
        cap.set(cv2.CAP_PROP_GAIN, config.CAMERA_GAIN)
    if not cap.isOpened() or not cap.read()[0]:
        raise SystemExit(f"Cannot open camera {index}")
    print(f"Camera {index} open")
    return cap


def _camera_index_by_name(name: str) -> int:
    """Índice de la cámara cuyo nombre contiene `name` (Windows); 0 si no la encuentra."""
    try:
        from cv2_enumerate_cameras import enumerate_cameras
        for cam in enumerate_cameras(cv2.CAP_MSMF):
            if name.lower() in cam.name.lower():
                return cam.index
    except Exception:  # sin el paquete o no es Windows
        pass
    return 0


def fresh_frame(cap: cv2.VideoCapture):
    for _ in range(config.STALE_FRAMES):
        cap.grab()
    ok, frame = cap.read()
    return frame if ok else None


def main() -> None:
    parser = argparse.ArgumentParser(description="Tile vision node (rosbridge)")
    parser.add_argument("--host", default="localhost", help="IP of the machine running rosbridge")
    parser.add_argument("--cam", type=int, default=None, help="camera index (default: by name)")
    parser.add_argument("--image", help="answer from this photo instead of the camera")
    parser.add_argument("--save", help="folder where each photo and its answer are stored")
    args = parser.parse_args()

    still = None
    cap = None
    if args.image:
        still = cv2.imread(args.image)
        if still is None:
            raise SystemExit(f"Cannot read {args.image}")
        print(f"No camera: answering from {args.image}")
    else:
        cap = open_camera(args.cam)

    ros = roslibpy.Ros(host=args.host, port=topics.ROSBRIDGE_PORT)
    ros.run()
    report = roslibpy.Topic(ros, topics.DOMINO_REPORT, topics.STRING)
    request = roslibpy.Topic(ros, topics.DOMINO_REQUEST, topics.INT8)
    report.advertise()
    busy = threading.Lock()

    def handle(n: int) -> None:
        try:
            frame = still if still is not None else fresh_frame(cap)
            if frame is None:
                answer = {"number": n, "found": False, "tile": None, "pick": None,
                          "aruco_error_mm": None, "message": "Table camera not available"}
            else:
                answer = find_pick(frame, n)
            report.publish({"data": json.dumps(answer)})
            print(f"<- {n}: {answer['tile']} {answer['pick']} {answer['message'] or ''}")
            if args.save and frame is not None:
                folder = Path(args.save)
                folder.mkdir(parents=True, exist_ok=True)
                base = folder / f"{datetime.now():%Y%m%d-%H%M%S}-n{n}"
                cv2.imwrite(str(base.with_suffix(".jpg")), frame)
                base.with_suffix(".json").write_text(json.dumps(answer, indent=2))
        finally:
            busy.release()

    def on_request(msg: dict) -> None:
        n = int(msg["data"])
        print(f"-> request {n}")
        if not busy.acquire(blocking=False):
            print("   ignored: still busy with the previous request")
            return
        threading.Thread(target=handle, args=(n,), daemon=True).start()

    request.subscribe(on_request)
    print(f"Connected to {args.host}:{topics.ROSBRIDGE_PORT}, waiting on {topics.DOMINO_REQUEST}")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        request.unsubscribe()
        ros.terminate()
        if cap is not None:
            cap.release()


if __name__ == "__main__":
    main()
