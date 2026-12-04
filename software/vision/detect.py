"""Run the cilantro detector on a camera or an image."""
import argparse
from collections import deque
from contextlib import redirect_stdout
import json
from pathlib import Path
import sys
import time

FIELD_WEIGHTS = Path(__file__).resolve().with_name("cilantro.pt")
PHOTO_WEIGHTS = FIELD_WEIGHTS.with_name("cilantro-photo.pt")
WINDOW = "Cilantro detector"
DEFAULT_IOU = 0.70


class CilantroDetector:
    def __init__(self, weights, confidence=0.35, size=416, device="cpu", iou=DEFAULT_IOU):
        from ultralytics import YOLO

        self.model = YOLO(str(weights), task="detect")
        if list(self.model.names.values()) != ["cilantro"]:
            raise ValueError("Expected a checkpoint trained with one class named cilantro.")
        self.confidence = confidence
        self.size = size
        self.device = device
        self.iou = iou

    def detect(self, frame):
        result = self.model.predict(
            frame, conf=self.confidence, iou=self.iou, imgsz=self.size,
            device=self.device, verbose=False,
        )[0]
        boxes = result.boxes
        if boxes is None:
            return []
        coords = boxes.xyxy.cpu().tolist()
        scores = boxes.conf.cpu().tolist()
        return [
            {"class": "cilantro", "score": round(score, 4),
             "xyxy": [round(value, 1) for value in box]}
            for box, score in zip(coords, scores)
        ]


def overlay(cv2, frame, detections, elapsed, detector, fps=None, paused=False, live=False, capture_ms=None):
    height, width = frame.shape[:2]
    scale = min(1.0, 1000 / width, 680 / height)
    if scale < 1.0:
        frame = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    padding = max(0, 620 - frame.shape[1])
    left = padding // 2
    header = 78
    preview = cv2.copyMakeBorder(frame, header, 0, left, padding - left,
                                 cv2.BORDER_CONSTANT, value=(255, 255, 255))
    scores = [d["score"] for d in detections]
    score_range = f"{min(scores):.2f}-{max(scores):.2f}" if scores else "--"
    rate = ""
    if paused:
        rate = "  |  Paused"
    elif fps is not None:
        rate = f"  |  {fps:.1f} processed FPS"
    capture = f"  |  USB frame {capture_ms:.0f} ms" if capture_ms is not None else ""
    lines = [
        f"Boxes {len(detections)}  |  Scores {score_range}  |  Detector {elapsed:.0f} ms{capture}{rate}",
        f"Frame {width}x{height}  |  Model size {detector.size}  |  Confidence {detector.confidence:.2f}  |  NMS IoU {detector.iou:.2f}",
        "Space pause / resume   R reset   Q quit" if live else "R reset   Q quit",
    ]
    for y, line in zip((20, 43, 65), lines):
        cv2.putText(preview, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (20, 20, 20), 1, cv2.LINE_AA)
    green = (64, 185, 74)
    for detection in detections:
        x1, y1, x2, y2 = (round(value * scale) for value in detection["xyxy"])
        x1, x2 = x1 + left, x2 + left
        y1, y2 = y1 + header, y2 + header
        cv2.rectangle(preview, (x1, y1), (x2, y2), green, 2)
        cv2.putText(preview, f'{detection["score"]:.2f}', (x1, max(header + 13, y1 - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, green, 2, cv2.LINE_AA)
    return preview


def infer(detector, frame):
    start = time.perf_counter()
    detections = detector.detect(frame)
    return detections, (time.perf_counter() - start) * 1000


def emit_frame(detector, frame, index, output):
    captured_at_ns = time.time_ns()
    detections, elapsed = infer(detector, frame)
    height, width = frame.shape[:2]
    print(json.dumps({
        "frame": index, "timestamp_ns": captured_at_ns, "width": width,
        "height": height, "inference_ms": round(elapsed, 1), "detections": detections,
    }), file=output, flush=True)


def preview(cv2, detector, camera=None, frame=None, latest=None):
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(WINDOW, 800, 700)
    names = ("Confidence (%)", "NMS overlap (%)", "Model size (32 px steps)")
    launch_settings = (detector.confidence, detector.iou, detector.size)
    defaults = (round(launch_settings[0] * 100), round(launch_settings[1] * 100), launch_settings[2] // 32)
    limits = (100, 100, max(30, defaults[2]))
    for name, value, limit in zip(names, defaults, limits):
        cv2.createTrackbar(name, WINDOW, value, limit, lambda _value: None)
    positions = defaults
    paused = False
    dirty = True
    redraw = True
    completed = deque(maxlen=20)
    first_pass = True
    while True:
        active = (camera is not None or latest is not None) and not paused
        current = tuple(cv2.getTrackbarPos(name, WINDOW) for name in names)
        if current != positions:
            if current[0] != positions[0]:
                detector.confidence = max(1, current[0]) / 100
            if current[1] != positions[1]:
                detector.iou = current[1] / 100
            if current[2] != positions[2]:
                detector.size = max(1, current[2]) * 32
            positions = current
            dirty = True
            completed.clear()
        new_frame = active and first_pass and frame is not None
        if active and not new_frame:
            candidate = latest.poll() if latest is not None else read_camera(camera)
            if candidate is not None:
                frame = candidate
                new_frame = True
        first_pass = False
        if new_frame or dirty:
            detections, elapsed = infer(detector, frame)
            dirty = False
            redraw = True
        if redraw:
            fps = None
            if active and len(completed) > 1:
                fps = (len(completed) - 1) / (completed[-1] - completed[0])
            cv2.imshow(WINDOW, overlay(cv2, frame, detections, elapsed, detector,
                                       fps=fps, paused=paused, live=camera is not None or latest is not None,
                                       capture_ms=latest.capture_ms if latest is not None else None))
            redraw = False
        key = cv2.waitKey(1 if new_frame else 10) & 0xFF
        if key in (ord("q"), 27) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            return
        if new_frame:
            completed.append(time.perf_counter())
        if key == ord(" ") and (camera is not None or latest is not None):
            paused = not paused
            completed.clear()
            redraw = True
        if key in (ord("r"), ord("R")):
            for name, value in zip(names, defaults):
                cv2.setTrackbarPos(name, WINDOW, value)
            detector.confidence, detector.iou, detector.size = launch_settings
            positions = defaults
            completed.clear()
            dirty = True


def read_camera(camera):
    ok, frame = camera.read()
    if not ok:
        raise RuntimeError("Camera stopped returning frames.")
    return frame


def run(args, json_output=None):
    import cv2

    detector = CilantroDetector(args.weights, args.confidence, args.size, args.device, args.iou)
    capture = None
    try:
        if args.image is not None:
            frame = cv2.imread(str(args.image))
            if frame is None:
                raise ValueError(f"Could not read image: {args.image}")
            if args.headless:
                emit_frame(detector, frame, 0, json_output)
            else:
                preview(cv2, detector, frame=frame)
            return

        source = args.stream if args.stream is not None else args.camera
        if args.memento is not None:
            from memento_capture import LatestMementoFrame, MementoCapture

            capture = MementoCapture(args.memento)
        else:
            capture = cv2.VideoCapture(source)
        if not capture.isOpened():
            raise RuntimeError("Could not open video stream. Check the URL and camera connection."
                               if args.stream is not None else
                               f"Could not open camera {args.camera}. Check your camera index and permissions.")
        if args.memento is not None:
            print("Requesting a frame from the MEMENTO…", file=sys.stderr, flush=True)
            first_frame = read_camera(capture)
            height, width = first_frame.shape[:2]
            print(f"Received {width}x{height} from the MEMENTO.", file=sys.stderr, flush=True)
            if args.snapshot is not None:
                detections, elapsed = infer(detector, first_frame)
                if not cv2.imwrite(str(args.snapshot), overlay(cv2, first_frame, detections, elapsed, detector)):
                    raise OSError(f"Could not save {args.snapshot}")
                print(f"Saved {args.snapshot} ({len(detections)} detections).")
                return
            if not args.headless:
                with LatestMementoFrame(capture) as latest:
                    preview(cv2, detector, frame=first_frame, latest=latest)
                return
            emit_frame(detector, first_frame, 0, json_output)
        if not args.headless:
            preview(cv2, detector, camera=capture)
            return
        index = 1 if args.memento is not None else 0
        while True:
            emit_frame(detector, read_camera(capture), index, json_output)
            index += 1
    finally:
        if capture is not None:
            capture.release()
        if not args.headless and args.snapshot is None:
            cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--camera", type=int, metavar="INDEX")
    source.add_argument("--memento", metavar="USB_PORT", help="Adafruit MEMENTO running the USB frame server")
    source.add_argument("--image", type=Path)
    source.add_argument("--stream", help="Network video stream URL (for example, an HTTP MJPEG feed)")
    parser.add_argument("--weights", type=Path, help="Override the camera or photo checkpoint")
    parser.add_argument("--confidence", type=float, default=0.35)
    parser.add_argument("--iou", type=float, default=DEFAULT_IOU, help="Overlap threshold for duplicate suppression")
    parser.add_argument("--size", type=int, help="Override model input size")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--headless", action="store_true", help="Write one JSON object per frame")
    parser.add_argument("--snapshot", type=Path, help="Save one annotated MEMENTO frame and exit")
    args = parser.parse_args()
    if args.snapshot is not None and (args.memento is None or args.headless):
        parser.error("--snapshot requires --memento and cannot be combined with --headless.")
    if args.weights is None:
        args.weights = PHOTO_WEIGHTS if args.image is not None else FIELD_WEIGHTS
    if args.size is None:
        args.size = 416 if args.weights.resolve() == FIELD_WEIGHTS else 320
    if not args.weights.is_file():
        parser.error(f"Missing model: {args.weights}. See README.md.")
    if not 0 < args.confidence <= 1:
        parser.error("--confidence must be above 0 and at most 1.")
    if not 0 <= args.iou <= 1:
        parser.error("--iou must be between 0 and 1.")
    if args.size < 32 or args.size % 32:
        parser.error("--size must be a positive multiple of 32.")
    try:
        if args.headless:
            output = sys.stdout
            with redirect_stdout(sys.stderr):
                run(args, json_output=output)
        else:
            run(args)
    except KeyboardInterrupt:
        return
    except (OSError, ValueError, RuntimeError, ImportError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
