import argparse
from pathlib import Path

import cv2

import common


def extract_frames(
    video_path,
    output_dir,
    interval=1.0,
    max_frames=0,
    prefix="frame",
    quality=95,
):
    video_path = Path(video_path).expanduser().resolve()
    if not video_path.is_file():
        raise FileNotFoundError(str(video_path))
    if interval <= 0:
        raise ValueError("--interval debe ser > 0")
    output_dir = Path(output_dir).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    capture = cv2.VideoCapture(str(video_path))
    if not capture.isOpened():
        raise RuntimeError(f"no se pudo abrir el video {video_path}")
    try:
        fps = float(capture.get(cv2.CAP_PROP_FPS) or 0.0)
        if fps <= 0:
            fps = 30.0
        total = int(capture.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
        step = max(1, int(round(fps * interval)))
        params = [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)]
        frame_index = 0
        saved = 0
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            if frame_index % step == 0:
                target = output_dir / f"{prefix}_{saved:03d}.jpg"
                if not cv2.imwrite(str(target), frame, params):
                    raise RuntimeError(f"no se pudo escribir {target}")
                saved += 1
                if max_frames > 0 and saved >= max_frames:
                    break
            frame_index += 1
    finally:
        capture.release()

    if saved == 0:
        raise RuntimeError("no se extrajeron frames del video")
    print(f"Video: {video_path.name} | fps={fps:.2f} | frames={total} | intervalo={interval}s")
    print(f"Frames guardados: {saved} -> {output_dir}")
    return saved


def build_parser():
    parser = argparse.ArgumentParser(description="Extrae frames de un video de captura")
    parser.add_argument("--video", required=True, help="ruta del video")
    parser.add_argument("--output-dir", default=None, help="carpeta de salida")
    parser.add_argument("--object", default=None, help="nombre del objeto")
    parser.add_argument("--capture-root", default=None, help="carpeta base de capturas")
    parser.add_argument("--interval", type=float, default=1.0, help="segundos entre frames")
    parser.add_argument("--max-frames", type=int, default=0, help="limite de frames (0 = todos)")
    parser.add_argument("--prefix", default="frame")
    parser.add_argument("--quality", type=int, default=95)
    return parser


def main():
    args = build_parser().parse_args()
    try:
        if args.output_dir:
            output_dir = Path(args.output_dir).expanduser().resolve()
        else:
            if not args.object:
                raise ValueError("indicar --output-dir o --object")
            output_dir = common.resolve_capture_dir(args.capture_root, args.object) / "frames"
        extract_frames(
            args.video,
            output_dir,
            interval=args.interval,
            max_frames=args.max_frames,
            prefix=args.prefix,
            quality=args.quality,
        )
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
