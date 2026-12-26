# /// script
# requires-python = ">=3.12"
# dependencies = ["pillow", "pillow-heif"]
# ///
"""Prepare a photo or screenshot for docs/img.

    uv run tools/prep_image.py SOURCE DEST [--max 1600]

Rotates the image upright, shrinks it to at most --max pixels on the long side,
strips all metadata (phone photos carry GPS coordinates in EXIF), and saves an
optimized JPEG or PNG, depending on DEST's extension.
"""

import argparse
import pathlib
import sys

from PIL import Image, ImageOps
from pillow_heif import register_heif_opener

register_heif_opener()  # lets Pillow open iPhone .HEIC photos

FORMATS = {".jpg": "JPEG", ".jpeg": "JPEG", ".png": "PNG"}


def prepare(source, dest, max_px):
    fmt = FORMATS.get(dest.suffix.lower())
    if fmt is None:
        sys.exit(f"{dest}: use a .jpg (photos) or .png (screenshots) extension")
    with Image.open(source) as img:
        img = ImageOps.exif_transpose(img)  # apply the camera's rotation before dropping EXIF
        img.thumbnail((max_px, max_px), Image.Resampling.LANCZOS)
        # Copying just the pixels into a fresh image leaves every bit of metadata behind.
        mode = "RGB" if fmt == "JPEG" else ("RGBA" if "A" in img.getbands() else "RGB")
        clean = Image.new(mode, img.size)
        clean.paste(img.convert(mode))
    dest.parent.mkdir(parents=True, exist_ok=True)
    if fmt == "JPEG":
        clean.save(dest, "JPEG", quality=82, optimize=True, progressive=True)
    else:
        clean.save(dest, "PNG", optimize=True)
    return clean.size


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("source", type=pathlib.Path)
    parser.add_argument("dest", type=pathlib.Path)
    parser.add_argument("--max", type=int, default=1600, help="longest side in pixels (default 1600)")
    args = parser.parse_args()
    width, height = prepare(args.source, args.dest, args.max)
    size_kb = args.dest.stat().st_size / 1024
    note = "  (over 300 KB: try a smaller --max)" if size_kb > 300 else ""
    print(f"{args.dest}: {width}x{height}, {size_kb:.0f} KB, metadata stripped{note}")


if __name__ == "__main__":
    main()
