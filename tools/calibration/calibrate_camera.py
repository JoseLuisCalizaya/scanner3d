import argparse
import json
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUTPUT = REPO_ROOT / "calibration" / "camera_calibration.json"
IMAGE_EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


def parse_pattern(text):
    cleaned = text.lower().replace(",", "x")
    parts = cleaned.split("x")
    if len(parts) != 2:
        raise ValueError("patron invalido; usar por ejemplo 9x6")
    cols = int(parts[0])
    rows = int(parts[1])
    if cols < 2 or rows < 2:
        raise ValueError("el patron debe tener al menos 2x2 esquinas interiores")
    return cols, rows


def list_images(input_path):
    path = Path(input_path).expanduser().resolve()
    if path.is_file():
        return [path]
    if not path.is_dir():
        raise FileNotFoundError(str(path))
    files = [item for item in path.iterdir() if item.is_file() and item.suffix.lower() in IMAGE_EXTENSIONS]
    files.sort(key=lambda item: item.name)
    if not files:
        raise ValueError("no se encontraron imagenes en la carpeta")
    return files


def detect_corners(gray, pattern):
    if hasattr(cv2, "findChessboardCornersSB"):
        found, corners = cv2.findChessboardCornersSB(gray, pattern, None)
        if found and corners is not None:
            return True, corners.astype(np.float32)
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    found, corners = cv2.findChessboardCorners(gray, pattern, None, flags=flags)
    if not found or corners is None:
        return False, None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1.0e-3)
    corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), criteria)
    return True, corners.astype(np.float32)


def calibrate(input_path, pattern_text, square_size, output_path, preview_dir=None, min_images=5):
    cols, rows = parse_pattern(pattern_text)
    pattern = (cols, rows)
    if square_size <= 0.0:
        raise ValueError("--square-size debe ser > 0")
    images = list_images(input_path)
    object_point = np.zeros((rows * cols, 3), np.float32)
    object_point[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * float(square_size)

    object_points = []
    image_points = []
    detected_names = []
    image_size = None
    preview_dir_path = Path(preview_dir).expanduser().resolve() if preview_dir else None
    if preview_dir_path is not None:
        preview_dir_path.mkdir(parents=True, exist_ok=True)

    for image_path in images:
        image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if image is None:
            print(f"[omitida] {image_path.name}: no se pudo leer")
            continue
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        height, width = gray.shape[:2]
        if image_size is None:
            image_size = (width, height)
        elif image_size != (width, height):
            print(f"[omitida] {image_path.name}: resolucion {width}x{height} distinta a {image_size[0]}x{image_size[1]}")
            continue
        found, corners = detect_corners(gray, pattern)
        if not found:
            print(f"[sin tablero] {image_path.name}")
            continue
        object_points.append(object_point.copy())
        image_points.append(corners.reshape(-1, 1, 2))
        detected_names.append(image_path.name)
        print(f"[ok] {image_path.name}: {len(corners)} esquinas")
        if preview_dir_path is not None:
            preview = image.copy()
            cv2.drawChessboardCorners(preview, pattern, corners.reshape(-1, 1, 2), found)
            cv2.imwrite(str(preview_dir_path / image_path.name), preview)

    if len(object_points) < min_images:
        raise ValueError(
            f"se detectaron {len(object_points)} imagenes con tablero; se requieren al menos {min_images}"
        )

    flags = 0
    rms, matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
        object_points, image_points, image_size, None, None, flags=flags
    )
    if matrix is None or distortion is None:
        raise RuntimeError("cv2.calibrateCamera no devolvio resultados")

    reprojection_sum = 0.0
    reprojection_count = 0
    for index in range(len(object_points)):
        projected, _ = cv2.projectPoints(
            object_points[index], rvecs[index], tvecs[index], matrix, distortion
        )
        error = cv2.norm(image_points[index], projected, cv2.NORM_L2) / np.sqrt(len(projected))
        reprojection_sum += float(error)
        reprojection_count += 1
    mean_error = reprojection_sum / max(1, reprojection_count)

    distortion_flat = distortion.reshape(-1).tolist()
    coefficients = [float(value) for value in distortion_flat[:5]]
    while len(coefficients) < 5:
        coefficients.append(0.0)

    result = {
        "image_width": int(image_size[0]),
        "image_height": int(image_size[1]),
        "fx": float(matrix[0, 0]),
        "fy": float(matrix[1, 1]),
        "cx": float(matrix[0, 2]),
        "cy": float(matrix[1, 2]),
        "k1": coefficients[0],
        "k2": coefficients[1],
        "p1": coefficients[2],
        "p2": coefficients[3],
        "k3": coefficients[4],
        "rms_reprojection_error_px": float(rms),
        "mean_reprojection_error_px": float(mean_error),
        "detected_images": int(len(detected_names)),
        "total_images": int(len(images)),
        "pattern_cols": int(cols),
        "pattern_rows": int(rows),
        "square_size": float(square_size),
    }
    output_path = Path(output_path).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")

    print("")
    print("Calibracion lista:")
    print(f"  imagenes detectadas: {len(detected_names)}/{len(images)}")
    print(
        f"  fx={result['fx']:.4f} fy={result['fy']:.4f} "
        f"cx={result['cx']:.4f} cy={result['cy']:.4f}"
    )
    print(
        "  distorsion: "
        f"k1={result['k1']:.6f} k2={result['k2']:.6f} p1={result['p1']:.6f} "
        f"p2={result['p2']:.6f} k3={result['k3']:.6f}"
    )
    print(f"  RMS reproyeccion: {result['rms_reprojection_error_px']:.4f} px")
    print(f"  archivo: {output_path}")
    return result


def main():
    parser = argparse.ArgumentParser(description="Calibra una camara a partir de fotos de tablero")
    parser.add_argument("--input", required=True, help="carpeta de fotos o imagen individual")
    parser.add_argument("--pattern", default="9x6", help="esquinas interiores columnas x filas")
    parser.add_argument("--square-size", type=float, default=18.0, help="lado del cuadro en mm")
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT))
    parser.add_argument("--preview-dir", default=None, help="carpeta opcional para esquinas detectadas")
    parser.add_argument("--min-images", type=int, default=5)
    args = parser.parse_args()
    try:
        calibrate(
            args.input,
            args.pattern,
            args.square_size,
            args.output,
            preview_dir=args.preview_dir,
            min_images=args.min_images,
        )
    except Exception as exc:
        raise SystemExit(f"Error: {exc}")


if __name__ == "__main__":
    main()
