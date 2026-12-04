"""Convert the extracted PixelCropRobot coriander Pascal VOC files to YOLO."""
import argparse
import json
from pathlib import Path
import re
import shutil
import xml.etree.ElementTree as ET

DAY = re.compile(r"^CORSA_([A-Za-z]{3})_(\d+)_", re.IGNORECASE)
STAGES = {"coty", "smallleaves", "coriander"}


def convert(xml_path):
    root = ET.parse(xml_path).getroot()
    width, height = (int(root.findtext(f"size/{axis}")) for axis in ("width", "height"))
    if min(width, height) <= 0:
        raise ValueError(f"Invalid image dimensions in {xml_path}")
    labels = []
    for obj in root.findall("object"):
        stage = (obj.findtext("name") or "").lower().strip()
        if stage not in STAGES:
            raise ValueError(f"Unexpected coriander stage {stage!r} in {xml_path}")
        x1, y1, x2, y2 = (
            float(obj.findtext(f"bndbox/{axis}"))
            for axis in ("xmin", "ymin", "xmax", "ymax")
        )
        x1, x2 = max(0, x1), min(width, x2)
        y1, y2 = max(0, y1), min(height, y2)
        if x2 <= x1 or y2 <= y1:
            raise ValueError(f"Invalid box in {xml_path}")
        coords = ((x1+x2)/(2*width), (y1+y2)/(2*height), (x2-x1)/width, (y2-y1)/height)
        labels.append("0 " + " ".join(f"{v:.7f}" for v in coords))
    return labels


def prepare(source, output):
    images = sorted(path for path in source.rglob("*") if
                    path.suffix.lower() in {".jpg", ".jpeg", ".png"} and
                    path.stem.upper().startswith("CORSA_") and
                    ("864_1152" in path.stem or "864_1152" in path.parts))
    xml_by_stem = {}
    for path in source.rglob("*.xml"):
        if path.stem.upper().startswith("CORSA_"):
            stem = path.stem.removesuffix(".jpg").lower()
            xml_by_stem.setdefault(stem, []).append(path)
    if len(images) != 321:
        raise ValueError(f"Expected 321 reduced coriander images; found {len(images)}")
    rows = []
    for image in images:
        candidates = xml_by_stem.get(image.stem.lower(), [])
        if len(candidates) != 1:
            raise ValueError(f"Expected one Pascal VOC annotation for {image.name}; found {len(candidates)}")
        month, day = DAY.match(image.stem).groups()
        date = (month.lower(), int(day))
        # Hold out an April and a June capture date to sample early and later growth.
        split = {("apr", 20): "val", ("jun", 22): "test"}.get(date, "train")
        rows.append((image, split, date, convert(candidates[0])))
    if output.exists():
        raise ValueError(f"Output already exists: {output}. Choose a new directory.")
    output.mkdir(parents=True)
    summary = {}
    for split in ("train", "val", "test"):
        (output / "images" / split).mkdir(parents=True)
        (output / "labels" / split).mkdir(parents=True)
        summary[split] = {"images": 0, "boxes": 0, "dates": set()}
    for image, split, (month, day), labels in rows:
        shutil.copyfile(image, output / "images" / split / image.name)
        (output / "labels" / split / (image.stem + ".txt")).write_text(
            "\n".join(labels) + "\n" if labels else "")
        summary[split]["images"] += 1
        summary[split]["boxes"] += len(labels)
        summary[split]["dates"].add(f"{month}-{day}")
    for stats in summary.values():
        stats["dates"] = sorted(stats["dates"])
    (output / "data.yaml").write_text(
        f"path: {json.dumps(str(output.resolve()))}\n"
        "train: images/train\nval: images/val\ntest: images/test\n"
        "names:\n  0: cilantro\n")
    report = json.dumps(summary, indent=2)
    (output / "split.json").write_text(report + "\n")
    print(report)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Extracted PixelCropRobot archive or coriander folder")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        prepare(args.source, args.output)
    except (ValueError, OSError, ET.ParseError) as error:
        parser.exit(1, f"{error}\n")
