"""Local browser interface for the V2 detector and row-alignment preview."""

import argparse
import base64
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading
import time
from urllib.parse import parse_qs, urlsplit
import webbrowser

import cv2
import numpy as np

from row_alignment import preview as row_preview

MAX_UPLOAD = 8 * 1024 * 1024


class Vision:
    def __init__(self, detector_dir):
        sys.path.insert(0, str(detector_dir))
        from detect import CilantroDetector, FIELD_WEIGHTS, PHOTO_WEIGHTS, infer

        self.detector_class = CilantroDetector
        self.weights = {"field": FIELD_WEIGHTS, "photo": PHOTO_WEIGHTS}
        self.infer = infer
        self.models = {}
        self.lock = threading.Lock()

    def analyze(self, image, query):
        mode = query.get("mode", [""])[0]
        if mode == "row":
            started = time.perf_counter()
            view, status = row_preview(image, show_labels=False)
            elapsed = (time.perf_counter() - started) * 1000
            ok, encoded = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 88])
            if not ok:
                raise RuntimeError("Could not render the row preview.")
            return {"status": status, "ms": round(elapsed), "jpeg": base64.b64encode(encoded).decode()}
        if mode != "detect":
            raise ValueError("Choose a mode.")

        model = query.get("model", ["field"])[0]
        confidence = float(query.get("confidence", ["0.01"])[0])
        iou = float(query.get("iou", ["0.45"])[0])
        size = int(query.get("size", ["640"])[0])
        if model not in self.weights or not 0 < confidence <= 1 or not 0 <= iou <= 1:
            raise ValueError("Invalid detector settings.")
        if size < 32 or size > 1280 or size % 32:
            raise ValueError("Input size must be a multiple of 32 between 32 and 1280.")

        with self.lock:
            if model not in self.models:
                self.models[model] = self.detector_class(self.weights[model], confidence, size, iou=iou)
            detector = self.models[model]
            detector.confidence, detector.iou, detector.size = confidence, iou, size
            detections, elapsed = self.infer(detector, image)
        return {"detections": detections, "ms": round(elapsed)}


class Handler(BaseHTTPRequestHandler):
    def send_body(self, status, content_type, body):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def send_json(self, status, value):
        self.send_body(status, "application/json", json.dumps(value).encode())

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/":
            self.send_body(HTTPStatus.OK, "text/html; charset=utf-8", self.server.page)
        elif path == "/favicon.ico":
            self.send_body(HTTPStatus.NO_CONTENT, "image/x-icon", b"")
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self):
        url = urlsplit(self.path)
        if url.path != "/analyze":
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        if self.headers.get("Host") != self.server.host or self.headers.get("Origin", self.server.url) != self.server.url:
            self.send_error(HTTPStatus.FORBIDDEN)
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= MAX_UPLOAD or self.headers.get_content_type() != "image/jpeg":
                raise ValueError("Send a JPEG frame under 8 MB.")
            image = cv2.imdecode(np.frombuffer(self.rfile.read(size), np.uint8), cv2.IMREAD_COLOR)
            if image is None or min(image.shape[:2]) < 32 or max(image.shape[:2]) > 1280:
                raise ValueError("Could not read the frame. Use an image between 32 and 1280 pixels per side.")
            result = self.server.vision.analyze(image, parse_qs(url.query))
        except (ValueError, cv2.error) as error:
            self.send_json(HTTPStatus.BAD_REQUEST, {"error": str(error)})
        except (OSError, RuntimeError) as error:
            self.log_error("%s", error)
            self.send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": "Could not process this frame."})
        else:
            self.send_json(HTTPStatus.OK, result)

    def log_request(self, code="-", size="-"):
        if isinstance(code, int) and code >= 400:
            super().log_request(code, size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("detector_dir", type=Path)
    parser.add_argument("--port", type=int, default=0)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    vision = Vision(args.detector_dir.resolve())
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.host = f"127.0.0.1:{server.server_port}"
        server.url = f"http://{server.host}"
        server.page = Path(__file__).with_name("cilantro_app.html").read_bytes()
        server.vision = vision
        print(f"Cilantro Vision · {server.url}\nPress Control-C to stop.", flush=True)
        if not args.no_browser:
            threading.Thread(target=webbrowser.open, args=(server.url,), daemon=True).start()
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
