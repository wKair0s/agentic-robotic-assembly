"""Generate PNG images from one FM811 RGB-D capture."""

import argparse
import json
from pathlib import Path
from struct import iter_unpack

from PIL import Image


def convert_capture(folder: Path) -> None:
    metadata = json.loads((folder / "capture.json").read_text(encoding="utf-8"))
    depth_info = metadata["depth"]
    shape = (depth_info["width"], depth_info["height"])
    raw = (folder / "depth16.raw").read_bytes()
    if len(raw) != 2 * shape[0] * shape[1]:
        raise ValueError("Depth16 file size does not match the capture dimensions.")

    values = [value for (value,) in iter_unpack("<H", raw)]
    valid = sorted(value for value in values if value)
    preview = Image.new("L", shape)
    if valid:
        low = valid[len(valid) // 50]
        high = valid[len(valid) * 49 // 50]
        span = max(1, high - low)
        preview.putdata([
            32 + round(223 * (1 - min(1, max(0, (value - low) / span))))
            if value else 0
            for value in values
        ])

    with Image.open(folder / "rgb.ppm") as rgb:
        rgb.save(folder / "rgb.png")
    Image.frombytes("I;16", shape, raw).save(folder / "depth16.png")
    preview.save(folder / "depth-preview.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="Directory containing one RGB-D capture")
    convert_capture(parser.parse_args().folder)
