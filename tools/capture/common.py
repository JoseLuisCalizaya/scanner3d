import csv
import re
import unicodedata
from pathlib import Path

IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}
REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CAPTURE_ROOT = REPO_ROOT / "data" / "captures"


def slugify(name):
    text = unicodedata.normalize("NFKD", name).encode("ascii", "ignore").decode("ascii")
    text = re.sub(r"[^A-Za-z0-9_-]+", "_", text).strip("_").lower()
    if not text:
        raise ValueError("nombre de objeto invalido")
    return text


def natural_key(path):
    parts = re.split(r"(\d+)", path.name.lower())
    return [int(part) if part.isdigit() else part for part in parts]


def collect_images(inputs):
    found = []
    for raw in inputs:
        path = Path(raw)
        if path.is_dir():
            candidates = [item for item in path.iterdir() if item.is_file()]
        elif path.is_file():
            candidates = [path]
        else:
            raise FileNotFoundError(str(path))
        for item in candidates:
            if item.suffix.lower() in IMAGE_EXTS:
                found.append(item.resolve())
    unique = sorted(set(found), key=natural_key)
    if not unique:
        raise ValueError("no se encontraron imagenes compatibles")
    return unique


def resolve_capture_dir(capture_root, object_name):
    root = Path(capture_root).expanduser().resolve() if capture_root else DEFAULT_CAPTURE_ROOT
    return root / slugify(object_name)


def capture_dir_from_args(args):
    if getattr(args, "capture_dir", None):
        return Path(args.capture_dir).expanduser().resolve()
    if not getattr(args, "object", None):
        raise ValueError("indicar --capture-dir o --object")
    return resolve_capture_dir(getattr(args, "capture_root", None), args.object)


def load_capture_items(capture_dir):
    capture_dir = Path(capture_dir)
    raw_dir = capture_dir / "raw"
    metadata_path = capture_dir / "metadata.csv"
    items = []
    if metadata_path.is_file():
        with metadata_path.open("r", encoding="utf-8", newline="") as handle:
            for row in csv.DictReader(handle):
                items.append(
                    {
                        "index": row.get("index", ""),
                        "file": row.get("file", ""),
                        "path": raw_dir / row.get("file", ""),
                        "ring": row.get("ring", ""),
                        "angle_deg": row.get("angle_deg", ""),
                    }
                )
        return items
    if not raw_dir.is_dir():
        raise FileNotFoundError(str(raw_dir))
    for idx, path in enumerate(sorted((p for p in raw_dir.iterdir() if p.is_file()), key=natural_key)):
        items.append(
            {
                "index": str(idx),
                "file": path.name,
                "path": path,
                "ring": "",
                "angle_deg": "",
            }
        )
    if not items:
        raise ValueError("no hay imagenes en raw/")
    return items


def add_capture_args(parser, include_object=True):
    parser.add_argument("--capture-dir", default=None, help="carpeta data/captures/<objeto>")
    if include_object:
        parser.add_argument("--object", default=None, help="nombre del objeto")
        parser.add_argument("--capture-root", default=None, help="carpeta base de capturas")
    return parser
