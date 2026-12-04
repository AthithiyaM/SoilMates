"""Run the existing cilantro field detector on the newest frame from the Pi."""

import argparse
from collections import deque
from http.client import HTTPConnection, HTTPException
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np

from pi_stream import Frames, Preview


def receive(frames):
    number = 0
    while True:
        connection = HTTPConnection("127.0.0.1", 8765, timeout=5)
        try:
            connection.request("GET", "/stream.mjpg")
            response = connection.getresponse()
            if response.status != 200:
                raise OSError(f"Pi preview HTTP {response.status}")
            while response.readline() == b"--frame\r\n":
                headers = {}
                while (line := response.readline().strip()):
                    name, value = line.split(b":", 1)
                    headers[name.lower()] = value.strip()
                size = int(headers[b"content-length"])
                jpeg = response.read(size)
                if len(jpeg) != size or response.readline() != b"\r\n":
                    break
                number += 1
                frames.publish(number, int(headers[b"x-pi-published-ns"]), jpeg)
        except (OSError, HTTPException, ValueError, KeyError):
            pass
        finally:
            connection.close()
        time.sleep(0.5)


def annotate(frame, detections, elapsed, fps):
    green = (83, 224, 137)
    for detection in detections:
        x1, y1, x2, y2 = map(round, detection["xyxy"])
        cv2.rectangle(frame, (x1, y1), (x2, y2), green, 2)
        cv2.putText(frame, f'Cilantro {detection["score"]:.0%}', (x1, max(18, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, green, 2, cv2.LINE_AA)
    preview = cv2.copyMakeBorder(frame, 48, 0, 0, 0, cv2.BORDER_CONSTANT, value=(24, 24, 24))
    rate = f"   |   {fps:.1f} processed fps" if fps else ""
    label = f"Cilantro detections: {len(detections)}   |   {elapsed:.0f} ms inference{rate}"
    cv2.putText(preview, label, (15, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (242, 242, 242), 1, cv2.LINE_AA)
    return preview


def process(detector, infer, incoming, output, server):
    recent = deque(maxlen=30)
    number = processed = positive = 0
    while True:
        packet = incoming.after(number)
        if packet is None:
            recent.clear()
            continue
        number, published_ns, jpeg = packet
        frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            continue
        detections, elapsed = infer(detector, frame)
        recent.append(time.monotonic())
        fps = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 1 else None
        preview = annotate(frame, detections, elapsed, fps)
        ok, annotated = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if ok:
            processed += 1
            positive += bool(detections)
            server.stats = {
                "received_frame": number, "processed": processed, "frames_with_detections": positive,
                "fps": round(fps, 1) if fps else None, "inference_ms": round(elapsed, 1),
                "confidence_threshold": detector.confidence, "nms_iou": detector.iou,
                "model_size": detector.size, "detections": detections,
            }
            output.publish(number, published_ns, annotated.tobytes())


class InferencePreview(Preview):
    title = "Live cilantro detector"

    def do_GET(self):
        if self.path != "/status":
            return super().do_GET()
        body = json.dumps(self.server.stats).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model_dir", type=Path)
    parser.add_argument("--confidence", type=float, default=0.35)
    parser.add_argument("--iou", type=float, default=0.70)
    parser.add_argument("--size", type=int, default=416)
    args = parser.parse_args()
    if not 0 < args.confidence <= 1:
        parser.error("--confidence must be above 0 and at most 1")
    if not 0 <= args.iou <= 1:
        parser.error("--iou must be between 0 and 1")
    if args.size < 32 or args.size % 32:
        parser.error("--size must be a positive multiple of 32")
    model_dir = args.model_dir.resolve()
    sys.path.insert(0, str(model_dir))
    from detect import CilantroDetector, infer

    detector = CilantroDetector(
        model_dir / "cilantro.pt", confidence=args.confidence, iou=args.iou, size=args.size,
    )
    incoming, output = Frames(), Frames()
    with ThreadingHTTPServer(("127.0.0.1", 8766), InferencePreview) as server:
        server.frames = output
        server.stats = {}
        threading.Thread(target=receive, args=(incoming,), daemon=True).start()
        threading.Thread(
            target=process, args=(detector, infer, incoming, output, server), daemon=True,
        ).start()
        print("Live cilantro detector at http://127.0.0.1:8766/", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
