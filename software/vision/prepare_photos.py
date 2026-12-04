"""Add labeled Herbify leaf photos to a prepared PixelCropRobot dataset."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
from urllib.parse import quote

REVISION = "b636d126eac58390502273908ae373ecf5f8171e"
REPO = "Phantom-fs/Herbify-Dataset"
CILANTRO = "Coriandrum sativum (Coriander)"
OTHER = ("Mentha (Mint)", "Ocimum basilicum (kamakasturi)", "Murraya koenigii (Curry)")
SOURCE = f"https://github.com/{REPO}/tree/{REVISION}"


def download(url, path):
    subprocess.run(["curl", "-fLsS", "--max-time", "45", "--retry", "1",
                    url, "-o", str(path)], check=True)


def leaf_box(image):
    import numpy as np

    pixels = np.asarray(image).astype("int16")
    low = pixels.min(axis=2)
    high = pixels.max(axis=2)
    # Herbify puts one isolated leaf on a white background.
    y, x = np.nonzero((low < 230) & (high - low >= 20))
    if len(x) < 50:
        raise ValueError("Could not derive a leaf box from the white background")
    width, height = image.size
    left, right = max(0, x.min() - 2), min(width, x.max() + 3)
    top, bottom = max(0, y.min() - 2), min(height, y.max() + 3)
    return ((left + right) / (2 * width), (top + bottom) / (2 * height),
            (right - left) / width, (bottom - top) / height)


def selected_images(index):
    images = [x["path"] for x in index["tree"] if x["type"] == "blob"
              and x["path"].lower().endswith(".jpg")]
    positives = sorted((p for p in images if f"/{CILANTRO}/" in p),
                       key=lambda path: int(Path(path).stem))[::2]
    if len(positives) != 40:
        raise ValueError(f"Expected 40 sampled cilantro photos, found {len(positives)}")
    for i, path in enumerate(positives):
        split = "train" if i < 24 else ("val" if i < 32 else "test")
        yield path, f"herbify_cilantro_{Path(path).stem}", split, True
    for i, species in enumerate(OTHER):
        group = sorted(p for p in images if f"/{species}/" in p)
        if len(group) < 12:
            raise ValueError(f"Not enough images for {species}")
        for j in range(12):
            split = "train" if j < 8 else ("val" if j < 10 else "test")
            yield group[j * len(group) // 12], f"herbify_other_{i}-{j:02d}", split, False


def prepare(base, output, index, cache=None):
    from PIL import Image, ImageOps

    if output.exists():
        raise ValueError(f"Output already exists: {output}")
    with TemporaryDirectory(dir=output.parent) as directory:
        staging = Path(directory) / "dataset"
        shutil.copytree(base / "images", staging / "images")
        shutil.copytree(base / "labels", staging / "labels", ignore=shutil.ignore_patterns("*.cache"))

        def add(record):
            path, stem, split, positive = record
            local = cache.get(stem) if cache else None
            if local is None:
                local = Path(directory) / f"{stem}.jpg"
                download(f"https://raw.githubusercontent.com/{REPO}/{REVISION}/{quote(path)}", local)
            with Image.open(local) as original:
                image = ImageOps.exif_transpose(original).convert("RGB")
            coords = leaf_box(image) if positive else ()
            image.save(staging / "images" / split / f"{stem}.jpg", quality=95)
            label = "0 " + " ".join(f"{v:.7f}" for v in coords) + "\n" if positive else ""
            (staging / "labels" / split / f"{stem}.txt").write_text(label)
            return {"source": path, "name": stem, "split": split, "cilantro": positive}

        with ThreadPoolExecutor(max_workers=8) as pool:
            records = list(pool.map(add, selected_images(index)))
        (staging / "photo_split.json").write_text(json.dumps({"source": SOURCE, "images": records}, indent=2) + "\n")
        (staging / "data.yaml").write_text(
            f"path: {json.dumps(str(output.resolve()))}\n"
            "train: images/train\nval: images/val\ntest: images/test\n"
            "names:\n  0: cilantro\n")
        staging.rename(output)
    print(f"Added {len(records)} Herbify images to {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base", type=Path, help="Directory made by prepare.py")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory() as directory:
        index_file = Path(directory) / "tree.json"
        download(f"https://api.github.com/repos/{REPO}/git/trees/{REVISION}?recursive=1", index_file)
        prepare(args.base, args.output, json.loads(index_file.read_text()))


if __name__ == "__main__":
    main()
