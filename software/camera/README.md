# Camera streaming and vision previews

Run commands from the repository root, using Python 3 in a virtual environment:

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r software/vision/requirements.txt
python software/camera/cilantro_app.py software/vision
```

The local browser interface supports webcam frames, field/photo checkpoints, and row alignment. Allow camera access when prompted. Row alignment uses a green-vegetation mask and manually chosen image guides; it is not cilantro classification or calibrated steering.

## Raspberry Pi to Mac

Install Python 3 and FFmpeg on the Pi. Copy `pi_stream.py` to the Pi and run:

```sh
python3 pi_stream.py /dev/video0
```

Use `pattern` instead of `/dev/video0` to test without a camera. Camera mode currently targets 640x480 at 20 fps; these are requested settings, not measured performance guarantees. `clip` and `portrait` expect local benchmark/portrait media beside the script; those large clips are not bundled.

The stream listens on Pi loopback port 8765. On the Mac, create an SSH tunnel using your own Pi username/hostname:

```sh
ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 USER@PI_HOST
```

Keep that terminal open. In another terminal, from the repo root with the environment active:

```sh
python software/camera/mac_inference.py software/vision --confidence 0.01 --iou 0.45 --size 640
```

Open http://127.0.0.1:8766/ for annotated video and http://127.0.0.1:8766/status for processing statistics. The lower confidence setting matches the previous demo launcher and can produce many false positives. The Python runner's default is 0.35. Inference runs on the Mac; the Pi captures/encodes video. Processed FPS and inference time do not measure detection accuracy.

## Row alignment on a video

```sh
python software/camera/row_alignment.py /path/to/video.mp4
```

Press Q or Escape to exit. Guides and thresholds in `row_alignment.py` are specific to the original footage and need adjustment for another camera/viewpoint. Original laptop-specific launchers, SSH keys, addresses, and large videos are intentionally omitted; use the commands above.
