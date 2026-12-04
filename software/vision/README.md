# Cilantro camera v2

Terminal application with an OpenCV preview and three adjustable detector controls. Press **Space** to pause the camera on a frame and try settings on the same image. Press **R** to restore the launch settings and **Q** or **Esc** to close the preview.

## Run

From this folder on macOS:

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python detect.py --image sample.jpg
python detect.py --camera 0
```

Allow Terminal or your editor to access the camera in macOS settings if prompted. Try `--camera 1` if the default camera is a different device. `--camera` loads the greenhouse checkpoint, and `--image` loads the checkpoint trained with close-up leaf photos. For a field or greenhouse photo, run `python detect.py --image sample.jpg --weights cilantro.pt`. Both checkpoints use a default confidence threshold of 0.35.

| Preview control | Terminal flag | Effect |
|---|---|---|
| Confidence | `--confidence 0.35` | Lower it to show weaker candidates, including more false positives. |
| NMS overlap | `--iou 0.70` | Lower it to suppress more overlapping boxes. In dense rows this can also remove boxes for neighbouring plants. |
| Model size | `--size 416` | Larger inputs can preserve smaller leaves and use more processing time. The slider moves in 32 px steps. The camera starts at 416 and close-up photos start at 320. |

The preview shows boxes per frame, the range of displayed scores, detector time, processed FPS, source dimensions and active settings. Detector time covers preprocessing, inference and postprocessing. Processed FPS measures the live preview loop, including camera reads and display. Detection count is per frame, so the same plant can appear in many consecutive frames. These live metrics do not measure accuracy without labeled reference images.

## Use a network camera

Once the camera firmware exposes an HTTP MJPEG stream, connect the Mac and camera
to the same reachable network and run:

```sh
python detect.py --stream 'http://CAMERA_IP/STREAM_PATH'
```

Use the actual stream URL printed by the camera firmware. The Mac runs the
greenhouse checkpoint and displays detections. Add `--headless` for JSON frames.
The MEMENTO's USB serial port is not the video stream. This package does not
install firmware on the camera.

## Run without a window

```sh
python detect.py --image sample.jpg --headless
python detect.py --camera 0 --headless
```

The runner emits one JSON object per processed frame. Each detection contains a class, score and `xyxy` box in original camera pixels. Frame dimensions and inference time are included. The timestamp is the host time just after acquiring the frame. Press Ctrl+C to exit a live run.

`CilantroDetector.detect(frame)` takes a BGR image array and returns detections without needing a display or a camera. The bundled runner uses PyTorch. If the embedded target uses another inference runtime, export the checkpoint to the format that target supports and keep the same detector output contract.

## Training data and reproduction

Both checkpoints start from a pretrained YOLO11n detector and use the coriander subset of PixelCropRobot v1.0. The seedling, small-leaf and mature stages share one `cilantro` class. The 222 greenhouse training images are in `data/yolo/images/train` after preparation, with labels in `data/yolo/labels/train`. In the full archive, the source photos are under `dataset_pcr/Coriander (CORSA)/864_1152`. Capture dates are kept separate across splits. `split.json` lists the dates and counts.

The photo checkpoint adds isolated leaf photos from Herbify, with cilantro boxes derived from the white background and visually checked on the test images. Mint, basil and curry leaves are included as negative examples. `photo_split.json` lists the exact source files and their splits. See `comparison.json` for the test results.

```sh
python fetch_pcr.py data/coriander
python prepare.py data/coriander data/yolo
python train.py data/yolo/data.yaml --epochs 10 --size 320 --freeze 10 --output runs/base
python train.py data/yolo/data.yaml --base runs/base/cilantro.pt --epochs 18 --size 416 --output runs/field
python prepare_photos.py data/yolo data/mixed
python train.py data/mixed/data.yaml --base runs/base/cilantro.pt --epochs 10 --size 320 --freeze 10 --output runs/photo
```

The fetch script downloads about 151 MB of the published archive using HTTP range requests. The archive is internally RAR5, despite its .zip extension. The script requires curl and bsdtar with RAR5 support. You can also extract the full archive yourself and pass the extracted folder to `prepare.py`. To reproduce the base weights, use [Ultralytics YOLO11n v8.3.0](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt) with `--base /path/to/yolo11n.pt`.

The sample is an unmodified greenhouse image from the test date. The close-up benchmark uses isolated leaves on white backgrounds, with only eight cilantro test images and six other-leaf photos. Performance on grocery bunches, outdoor cilantro rows and live robot footage remains unmeasured. The greenhouse checkpoints frequently flag carrot and arugula images. The JSON boxes are image coordinates. Wheel clearance requires camera geometry and separate navigation logic.

Data and sample attribution: Rodrigues, L., Terra, F., Magalhães, S., Santos, F., Moura, P., and Cunha, M. (2021). *PixelCropRobot dataset: images of vegetables crops in different phenological stages taken in greenhouses* (v1.0). Zenodo. [DOI: 10.5281/zenodo.7433286](https://doi.org/10.5281/zenodo.7433286). CC BY 4.0. The checkpoint is adapted from Ultralytics YOLO11 under AGPL-3.0. See [Ultralytics](https://github.com/ultralytics/ultralytics).

Close-up data attribution: Sheth, F., Chatter, I., Jasra, M., Kumar, G., and Sharma, R. (2025). *Herbify*. [Source dataset and CC BY-NC 4.0 terms](https://github.com/Phantom-fs/Herbify-Dataset/tree/b636d126eac58390502273908ae373ecf5f8171e). The photo checkpoint uses these data for the noncommercial capstone prototype.
