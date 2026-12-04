"""Fetch only the annotated coriander section of PixelCropRobot v1.0."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory
import zlib

URL = "https://zenodo.org/records/7433286/files/dataset_pcr.zip?download=1"
ARCHIVE_SIZE = 28789930585
# The published file has a .zip name but is a RAR5 archive. These offsets
# refer to this exact Zenodo version, from the first reduced coriander image
# through the end of its annotation directories.
FIRST_BYTE = 7409383593
LAST_BYTE = 7560070920
CHUNK_SIZE = 40_000_000
RAR_SIGNATURE = b"Rar!\x1a\x07\x01\x00"


def rar_header(body):
    if len(body) >= 128:
        raise ValueError("Short header expected")
    data = bytes([len(body)]) + body
    return zlib.crc32(data).to_bytes(4, "little") + data


def fetch_chunk(start, end, path):
    headers = path.with_suffix(".headers")
    subprocess.run(
        ["curl", "--fail", "--silent", "--show-error", "--location",
         "--retry", "2", "--max-time", "180", "--max-filesize", str(CHUNK_SIZE),
         "--range", f"{start}-{end}", "--dump-header", str(headers),
         "--output", str(path), URL],
        check=True,
    )
    ranges = re.findall(r"^content-range:\s*bytes (.+)$", headers.read_text(), re.I | re.M)
    if not ranges or ranges[-1].strip() != f"{start}-{end}/{ARCHIVE_SIZE}":
        raise RuntimeError("Zenodo returned an unexpected byte range.")
    if path.stat().st_size != end-start+1:
        raise RuntimeError("The archive chunk was truncated.")
    return path


def extract(chunks, destination, temporary):
    subset = temporary / "coriander.rar"
    with subset.open("wb") as archive:
        archive.write(RAR_SIGNATURE + rar_header(b"\x01\x00\x00"))
        for chunk in chunks:
            with chunk.open("rb") as source:
                shutil.copyfileobj(source, archive)
        archive.write(rar_header(b"\x05\x00\x00"))
    staged = temporary / "extracted"
    staged.mkdir()
    subprocess.run(["bsdtar", "-xf", str(subset), "-C", str(staged)], check=True)
    coriander = staged / "dataset_pcr" / "Coriander (CORSA)"
    counts = (len(list((coriander / "864_1152").glob("*.jpg"))),
              len(list((coriander / "pascalvoc_annotations").glob("*.xml"))))
    if counts != (321, 321):
        raise RuntimeError(f"Expected 321 images and 321 XMLs, found {counts}.")
    shutil.move(str(coriander), str(destination))
    print(f"Extracted {counts[0]} coriander images and {counts[1]} annotations to {destination}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    destination = args.output.resolve()
    if destination.exists():
        parser.error(f"Output already exists: {destination}")
    if not all(shutil.which(command) for command in ("curl", "bsdtar")):
        parser.error("Install curl and bsdtar, or extract the full archive and run prepare.py.")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=destination.parent) as tmp:
        temporary = Path(tmp)
        with ThreadPoolExecutor(max_workers=4) as executor:
            jobs = [
                executor.submit(fetch_chunk, start, min(start + CHUNK_SIZE - 1, LAST_BYTE),
                                temporary / f"chunk-{index}.bin")
                for index, start in enumerate(range(FIRST_BYTE, LAST_BYTE + 1, CHUNK_SIZE))
            ]
            chunks = [job.result() for job in jobs]
        extract(chunks, destination, temporary)


if __name__ == "__main__":
    main()
