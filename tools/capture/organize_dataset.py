import argparse
import csv
import math
import shutil
from pathlib import Path

from PIL import Image

import common


def organize(inputs, object_name, capture_root=None, rings=3, force=False):
    if rings < 1:
        raise ValueError("--rings debe ser >= 1")
    sources = common.collect_images(inputs)
    capture_dir = common.resolve_capture_dir(capture_root, object_name)
    raw_dir = capture_dir / "raw"
    raw_resolved = raw_dir.resolve()
    if any(src == raw_resolved or raw_resolved in src.parents for src in sources):
        raise ValueError("la entrada no puede estar dentro de raw/")
    if raw_dir.exists() and any(raw_dir.iterdir()):
        if not force:
            raise FileExistsError(f"{raw_dir} ya contiene archivos; usar --force")
        shutil.rmtree(raw_dir)

    valid = []
    for src in sources:
        try:
            with Image.open(src) as img:
                width, height = img.size
        except Exception as exc:
            print(f"omitida {src.name}: {exc}")
            continue
        valid.append((src, width, height))
    if not valid:
        raise ValueError("no hay imagenes legibles")

    raw_dir.mkdir(parents=True, exist_ok=True)
    for sub in ("video", "frames", "evidence"):
        (capture_dir / sub).mkdir(exist_ok=True)

    per_ring = math.ceil(len(valid) / rings)
    rows = []
    for idx, (src, width, height) in enumerate(valid):
        ext = src.suffix.lower()
        if ext == ".jpeg":
            ext = ".jpg"
        elif ext == ".tiff":
            ext = ".tif"
        name = f"img_{idx:03d}{ext}"
        dst = raw_dir / name
        shutil.copy2(src, dst)
        ring = idx // per_ring + 1
        angle = (idx % per_ring) * 360.0 / per_ring
        rows.append(
            {
                "index": idx,
                "file": name,
                "original_name": src.name,
                "ring": ring,
                "angle_deg": f"{angle:.1f}",
                "width": width,
                "height": height,
                "size_bytes": dst.stat().st_size,
            }
        )

    metadata_path = capture_dir / "metadata.csv"
    with metadata_path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    print(f"Objeto: {common.slugify(object_name)}")
    print(f"Fotos copiadas: {len(rows)} -> {raw_dir}")
    print(f"Anillos: {rings} ({per_ring} fotos por anillo)")
    print(f"Metadata: {metadata_path}")
    return capture_dir


def build_parser():
    parser = argparse.ArgumentParser(description="Organiza y renombra fotos en data/captures/<objeto>/raw")
    parser.add_argument("--input", nargs="+", required=True, help="carpeta(s) o fotos de entrada")
    parser.add_argument("--object", required=True, help="nombre del objeto")
    parser.add_argument("--capture-root", default=None, help="carpeta base de capturas")
    parser.add_argument("--rings", type=int, default=3, help="cantidad de anillos")
    parser.add_argument("--force", action="store_true", help="reemplaza raw/ existente")
    return parser


def main():
    args = build_parser().parse_args()
    try:
        organize(args.input, args.object, args.capture_root, args.rings, args.force)
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
