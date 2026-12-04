"""Request one JPEG at a time from the MEMENTO USB frame server."""
import base64
import time


class MementoCapture:
    def __init__(self, port):
        import serial

        self.port = serial.Serial(port, 115200, timeout=0.5, write_timeout=2)
        self.port.reset_input_buffer()

    def isOpened(self):
        return self.port.is_open

    def release(self):
        self.port.close()

    def read(self):
        import cv2
        import numpy as np

        self.port.write(b"FRAME\n")
        deadline = time.monotonic() + 8
        encoded = bytearray()
        receiving = False
        while time.monotonic() < deadline:
            line = self.port.readline(2048).strip()
            if line.startswith(b"MEMENTO BIN "):
                size = int(line.split()[-1])
                if not 0 < size <= 2_000_000:
                    raise RuntimeError("Invalid MEMENTO JPEG size.")
                payload = bytearray()
                while len(payload) < size and time.monotonic() < deadline:
                    payload.extend(self.port.read(size - len(payload)))
                if len(payload) != size:
                    raise RuntimeError(f"Incomplete MEMENTO JPEG: {len(payload)}/{size} bytes.")
                frame = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
                return frame is not None, frame
            if line == b"MEMENTO JPEG":
                receiving = True
                encoded.clear()
            elif line == b"MEMENTO ERROR":
                raise RuntimeError("MEMENTO camera capture failed.")
            elif receiving and line == b"MEMENTO END":
                jpeg = base64.b64decode(encoded, validate=True)
                frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                return frame is not None, frame
            elif receiving:
                encoded.extend(line)
                if len(encoded) > 2_000_000:
                    raise RuntimeError("MEMENTO frame exceeded the USB frame limit.")
        raise RuntimeError("No MEMENTO frame received. Check that the camera is running memento/code.py.")


class LatestMementoFrame:
    """Keep one unread frame while inference and drawing run on the main thread."""

    def __init__(self, capture):
        from threading import Event, Lock, Thread

        self.capture = capture
        self.stopped = Event()
        self.lock = Lock()
        self.latest = None
        self.error = None
        self.capture_ms = None
        self.worker = Thread(target=self._capture, daemon=True)

    def __enter__(self):
        self.worker.start()
        return self

    def __exit__(self, *_):
        self.stopped.set()
        self.worker.join()

    def _capture(self):
        try:
            while not self.stopped.is_set():
                start = time.monotonic()
                ok, frame = self.capture.read()
                if not ok:
                    raise RuntimeError("MEMENTO returned an invalid JPEG.")
                with self.lock:
                    self.latest = (frame, (time.monotonic() - start) * 1000)
        except Exception as error:
            with self.lock:
                self.error = error

    def poll(self):
        with self.lock:
            if self.error is not None:
                raise self.error
            item, self.latest = self.latest, None
        if item is None:
            return None
        frame, self.capture_ms = item
        return frame
