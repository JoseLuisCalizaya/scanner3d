import argparse
import shutil
from pathlib import Path

import common
import extract_frames
import make_contact_sheet
import organize_dataset
import qc_check


def build_parser():
    parser = argparse.ArgumentParser(description="Fase 1: organizar fotos, QC, contact sheet y video opcional")
    parser.add_argument("--input", nargs="+", required=True, help="carpeta(s) o fotos de entrada")
    parser.add_argument("--object", required=True, help="nombre del objeto")
    parser.add_argument("--capture-root", default=None, help="carpeta base de capturas")
    parser.add_argument("--rings", type=int, default=3, help="cantidad de anillos")
    parser.add_argument("--force", action="store_true", help="reemplaza raw/ existente")
    parser.add_argument("--video", default=None, help="video de captura opcional")
    parser.add_argument("--video-interval", type=float, default=1.0)
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--thumb-width", type=int, default=320)
    parser.add_argument("--cols", type=int, default=6)
    parser.add_argument("--strict", action="store_true", help="devuelve error si hay fotos para revisar")
    return parser


def main():
    args = build_parser().parse_args()
    try:
        capture_dir = organize_dataset.organize(
            args.input,
            args.object,
            args.capture_root,
            args.rings,
            args.force,
        )
        summary = qc_check.run_qc(capture_dir)
        sheet = make_contact_sheet.make_contact_sheet(
            capture_dir,
            thumb_width=args.thumb_width,
            cols=args.cols,
        )
        frames_count = 0
        if args.video:
            video = Path(args.video).expanduser().resolve()
            if not video.is_file():
                raise FileNotFoundError(str(video))
            video_dir = capture_dir / "video"
            video_dir.mkdir(exist_ok=True)
            target = video_dir / video.name
            if target != video:
                shutil.copy2(video, target)
            frames_count = extract_frames.extract_frames(
                target,
                capture_dir / "frames",
                interval=args.video_interval,
                max_frames=args.max_frames,
            )
        print("\nFase 1 completada:")
        print(f"  Fotos: {capture_dir / 'raw'}")
        print(f"  Metadata: {capture_dir / 'metadata.csv'}")
        print(f"  Reporte QC: {capture_dir / 'qc_report.csv'}")
        print(f"  Resumen QC: {capture_dir / 'qc_summary.json'}")
        print(f"  Contact sheet: {sheet}")
        if frames_count:
            print(f"  Frames de video: {capture_dir / 'frames'} ({frames_count})")
        if summary["review"] or summary["fail"]:
            print(f"  Fotos para revisar: {summary['review']} | errores: {summary['fail']}")
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    if args.strict and (summary["review"] or summary["fail"]):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
