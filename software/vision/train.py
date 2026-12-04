"""Fine-tune YOLO11n on the prepared PixelCropRobot coriander dataset."""
import argparse
import json
from pathlib import Path
import shutil


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path, help="data.yaml from prepare.py")
    parser.add_argument("--base", default="yolo11n.pt")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--epochs", type=int, default=30)
    parser.add_argument("--size", type=int, default=416)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--freeze", type=int, default=0, help="Number of initial layers to freeze")
    parser.add_argument("--output", type=Path, default=Path("runs/cilantro"))
    args = parser.parse_args()

    from ultralytics import YOLO

    run = args.output.resolve()
    if run.exists():
        parser.error(f"Output already exists: {run}")
    model = YOLO(args.base)
    model.train(
        data=str(args.data.resolve()), epochs=args.epochs, imgsz=args.size,
        batch=args.batch, device=args.device, workers=0, seed=42,
        project=str(run.parent), name=run.name, freeze=args.freeze, amp=False,
        plots=False, cache=False, mosaic=0.5, close_mosaic=2, patience=0,
    )
    checkpoint = run / "weights" / "best.pt"
    if not checkpoint.is_file():
        raise FileNotFoundError(checkpoint)
    metrics = YOLO(checkpoint).val(
        data=str(args.data.resolve()), split="test", imgsz=args.size,
        batch=args.batch, device=args.device, workers=0, plots=False,
        project=str(run), name="test",
    )
    report = {key: float(value) for key, value in metrics.results_dict.items()}
    (run / "test_metrics.json").write_text(json.dumps(report, indent=2) + "\n")
    shutil.copyfile(checkpoint, run / "cilantro.pt")
    print(f"Checkpoint: {run / 'cilantro.pt'}")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
