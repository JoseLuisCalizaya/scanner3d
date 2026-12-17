import argparse
import csv
import math
from datetime import datetime
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont, ImageOps

import common

STATUS_COLORS = {
    "ok": (53, 196, 107),
    "review": (240, 165, 49),
    "fail": (229, 83, 75),
}


def load_font(size):
    candidates = [
        "/usr/share/fonts/TTF/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/liberation/DejaVuSans.ttf",
    ]
    for candidate in candidates:
        if Path(candidate).is_file():
            return ImageFont.truetype(candidate, size)
    try:
        return ImageFont.load_default(size=size)
    except TypeError:
        return ImageFont.load_default()


def load_qc_status(capture_dir):
    report = Path(capture_dir) / "qc_report.csv"
    if not report.is_file():
        return {}
    statuses = {}
    with report.open("r", encoding="utf-8", newline="") as handle:
        for row in csv.DictReader(handle):
            statuses[row.get("file", "")] = row.get("status", "")
    return statuses


def make_contact_sheet(capture_dir, output=None, thumb_width=320, cols=6):
    capture_dir = Path(capture_dir)
    items = common.load_capture_items(capture_dir)
    statuses = load_qc_status(capture_dir)
    output_path = Path(output).expanduser().resolve() if output else capture_dir / "contact_sheet.png"
    output_path.parent.mkdir(parents=True, exist_ok=True)

    thumb_height = int(round(thumb_width * 0.75))
    label_height = 52
    margin = 24
    gap = 18
    header_height = 88
    cols = max(1, cols)
    rows = math.ceil(len(items) / cols)

    sheet_width = margin * 2 + cols * thumb_width + (cols - 1) * gap
    sheet_height = header_height + rows * (thumb_height + label_height + gap) + margin
    sheet = Image.new("RGB", (sheet_width, sheet_height), (20, 23, 28))
    draw = ImageDraw.Draw(sheet)

    title_font = load_font(30)
    subtitle_font = load_font(16)
    label_font = load_font(14)
    detail_font = load_font(12)

    title = f"{capture_dir.name} | {len(items)} fotos"
    subtitle = f"Contact sheet - Fase 1 | {datetime.now().strftime('%Y-%m-%d %H:%M')}"
    draw.text((margin, 20), title, fill=(240, 243, 247), font=title_font)
    draw.text((margin, 58), subtitle, fill=(150, 160, 172), font=subtitle_font)

    for idx, item in enumerate(items):
        row = idx // cols
        col = idx % cols
        x = margin + col * (thumb_width + gap)
        y = header_height + row * (thumb_height + label_height + gap)
        status = statuses.get(item["file"], "na")
        border = STATUS_COLORS.get(status, (92, 103, 115))
        draw.rounded_rectangle(
            (x - 2, y - 2, x + thumb_width + 2, y + thumb_height + label_height + 2),
            radius=8,
            fill=(30, 35, 43),
            outline=border,
            width=3,
        )

        image = None
        path = Path(item["path"])
        if path.is_file():
            try:
                with Image.open(path) as source:
                    image = ImageOps.exif_transpose(source).convert("RGB")
            except Exception:
                image = None
        if image is not None:
            thumb = ImageOps.contain(image, (thumb_width - 8, thumb_height - 8), Image.Resampling.LANCZOS)
            px = x + (thumb_width - thumb.width) // 2
            py = y + (thumb_height - thumb.height) // 2
            sheet.paste(thumb, (px, py))
        else:
            draw.rectangle((x + 4, y + 4, x + thumb_width - 4, y + thumb_height - 4), fill=(54, 60, 70))
            draw.text((x + 14, y + thumb_height // 2), "sin imagen", fill=(190, 195, 202), font=label_font)

        ring = item.get("ring", "")
        angle = item.get("angle_deg", "")
        line1 = item["file"]
        line2 = f"anillo {ring} | angulo {angle} deg | {status}"
        draw.text((x + 8, y + thumb_height + 7), line1, fill=(240, 243, 247), font=label_font)
        draw.text((x + 8, y + thumb_height + 27), line2, fill=(160, 170, 182), font=detail_font)

    sheet.save(output_path, format="PNG")
    print(f"Contact sheet: {output_path} ({len(items)} fotos, {cols} columnas)")
    return output_path


def build_parser():
    parser = argparse.ArgumentParser(description="Genera contact_sheet.png con las fotos del dataset")
    common.add_capture_args(parser)
    parser.add_argument("--output", default=None, help="ruta de salida PNG")
    parser.add_argument("--thumb-width", type=int, default=320)
    parser.add_argument("--cols", type=int, default=6)
    return parser


def main():
    args = build_parser().parse_args()
    try:
        capture_dir = common.capture_dir_from_args(args)
        make_contact_sheet(
            capture_dir,
            output=args.output,
            thumb_width=args.thumb_width,
            cols=args.cols,
        )
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
