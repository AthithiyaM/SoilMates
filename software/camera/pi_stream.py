#!/usr/bin/env python3
"""Serve the newest JPEG from a test pattern, an uploaded clip, or a webcam."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import subprocess
import threading
import time


class Frames:
    def __init__(self):
        self.changed = threading.Condition()
        self.latest = None
        self.ended = False

    def publish(self, number, published_ns, jpeg):
        with self.changed:
            self.latest = number, published_ns, jpeg
            self.changed.notify_all()

    def read(self, pipe):
        number = 0
        try:
            while pipe.readline().rstrip() == b"--ffmpeg":
                size = 0
                for header in iter(pipe.readline, b""):
                    if not header.strip():
                        break
                    if header.lower().startswith(b"content-length:"):
                        size = int(header.split(b":", 1)[1])
                if size <= 0:
                    break
                jpeg = pipe.read(size)
                if len(jpeg) != size or pipe.readline() != b"\r\n":
                    break
                number += 1
                self.publish(number, time.monotonic_ns(), jpeg)
        finally:
            with self.changed:
                self.ended = True
                self.changed.notify_all()

    def after(self, number):
        with self.changed:
            ready = self.changed.wait_for(
                lambda: self.ended or (self.latest and self.latest[0] > number),
                timeout=5,
            )
            return self.latest if ready and not self.ended else None


class Preview(BaseHTTPRequestHandler):
    title = "Raspberry Pi stream"

    def do_GET(self):
        if self.path == "/":
            body = (
                f'<!doctype html><meta charset="utf-8"><title>{self.title}</title>'.encode()
                + b'<style>body{margin:0;min-height:100vh;display:grid;place-items:center;'
                b'background:#141414}img{max-width:100vw;max-height:100vh}</style>'
                b'<img src="/stream.mjpg" alt="Raspberry Pi stream">'
            )
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path != "/stream.mjpg":
            self.send_error(404)
            return

        frame = self.server.frames.after(0)
        if frame is None:
            self.send_error(503, "No video frames available")
            return

        self.connection.settimeout(5)
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            while frame is not None:
                number, published_ns, jpeg = frame
                headers = (
                    "--frame\r\nContent-Type: image/jpeg\r\n"
                    f"Content-Length: {len(jpeg)}\r\n"
                    f"X-Frame-Number: {number}\r\n"
                    f"X-Pi-Published-Ns: {published_ns}\r\n\r\n"
                )
                self.wfile.write(headers.encode("ascii") + jpeg + b"\r\n")
                frame = self.server.frames.after(number)
        except (ConnectionError, TimeoutError):
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", help="pattern, clip, portrait, or a V4L2 camera device path")
    args = parser.parse_args()
    encoding = ["-vf", "fps=20,scale=640:480", "-c:v", "mjpeg", "-q:v", "5"]
    description = "640x480, target 20 fps"
    if args.source == "pattern":
        source = ["-re", "-f", "lavfi", "-i", "testsrc2=size=640x480:rate=20"]
    elif args.source in {"clip", "portrait"}:
        stem = "benchmark" if args.source == "clip" else "portrait"
        replay = Path(__file__).with_name(f"{stem}-mjpeg.avi")
        clip = replay if replay.is_file() else replay.with_name(f"{stem}.mp4")
        if not clip.is_file():
            parser.error(f"uploaded clip missing: {clip}")
        source = ["-re", "-stream_loop", "-1", "-i", str(clip)]
        if clip == replay:
            encoding = ["-c:v", "copy"]
            description = "source frame rate from prepared replay"
        else:
            encoding = ["-vf", "scale=1280:-2", "-c:v", "mjpeg", "-q:v", "5"]
            description = "1280 pixels wide, source frame rate"
    else:
        source = ["-f", "v4l2", "-i", args.source]

    command = [
        "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", *source,
        "-map", "0:v:0", "-an", *encoding,
        "-f", "mpjpeg", "-boundary_tag", "ffmpeg", "pipe:1",
    ]
    with subprocess.Popen(command, stdout=subprocess.PIPE) as encoder:
        try:
            frames = Frames()
            threading.Thread(target=frames.read, args=(encoder.stdout,), daemon=True).start()
            if frames.after(0) is None:
                raise SystemExit("FFmpeg produced no frames. Check the source and device permissions.")
            with ThreadingHTTPServer(("127.0.0.1", 8765), Preview) as server:
                server.frames = frames
                print(f"Streaming {args.source} at {description}", flush=True)
                server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            encoder.terminate()


if __name__ == "__main__":
    main()
