import argparse
import csv
import hashlib
import json
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

import common


def file_digest(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def dhash(gray, hash_size=8):
    resized = cv2.resize(gray, (hash_size + 1, hash_size), interpolation=cv2.INTER_AREA)
    diff = resized[:, 1:] > resized[:, :-1]
    value = 0
    for bit in diff.flatten():
        value = (value << 1) | int(bit)
    return value


def hamming(a, b):
    return bin(a ^ b).count("1")


def run_qc(
    capture_dir,
    blur_threshold=60.0,
    dark_threshold=40.0,
    bright_threshold=215.0,
    clip_threshold=0.75,
    duplicate_hamming=2,
):
    capture_dir = Path(capture_dir)
    items = common.load_capture_items(capture_dir)
    rows = []
    seen_exact = {}
    prior_hashes = []

    for item in items:
        path = Path(item["path"])
        base = {
            "index": item["index"],
            "file": item["file"],
            "ring": item["ring"],
            "angle_deg": item["angle_deg"],
        }
        issues = []
        status = "ok"
        duplicate_of = ""
        blur_score = ""
        mean_luma = ""
        clipped_ratio = ""
        width = ""
        height = ""

        if not path.is_file():
            issues.append("missing_file")
            status = "fail"
        else:
            digest = file_digest(path)
            if digest in seen_exact:
                duplicate_of = seen_exact[digest]
                issues.append("exact_duplicate")
            else:
                seen_exact[digest] = item["index"] or item["file"]

            image = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if image is None:
                issues.append("unreadable")
                status = "fail"
            else:
                height, width = image.shape[:2]
                gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
                max_side = max(height, width)
                scale = 1024.0 / max_side
                gray_metric = gray
                if scale < 1.0:
                    gray_metric = cv2.resize(
                        gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA
                    )
                blur_score = float(cv2.Laplacian(gray_metric, cv2.CV_64F).var())
                mean_luma = float(gray_metric.mean())
                clipped_ratio = float(np.mean((gray_metric <= 5) | (gray_metric >= 250)))
                current_hash = dhash(gray_metric)

                if not duplicate_of:
                    nearest = None
                    for other_index, other_hash in prior_hashes:
                        dist = hamming(current_hash, other_hash)
                        if nearest is None or dist < nearest[0]:
                            nearest = (dist, other_index)
                    if nearest is not None and nearest[0] <= duplicate_hamming:
                        duplicate_of = nearest[1]
                        issues.append("near_duplicate")
                prior_hashes.append((item["index"] or item["file"], current_hash))

                if blur_score < blur_threshold:
                    issues.append("low_sharpness")
                if mean_luma < dark_threshold:
                    issues.append("dark")
                if mean_luma > bright_threshold:
                    issues.append("bright")
                if clipped_ratio > clip_threshold:
                    issues.append("clipped")
                if status != "fail" and issues:
                    status = "review"

        row = dict(base)
        row.update(
            {
                "width": width,
                "height": height,
                "blur_score": f"{blur_score:.3f}" if blur_score != "" else "",
                "mean_luma": f"{mean_luma:.2f}" if mean_luma != "" else "",
                "clipped_ratio": f"{clipped_ratio:.4f}" if clipped_ratio != "" else "",
                "duplicate_of": duplicate_of,
                "status": status,
                "issues": ";".join(issues),
            }
        )
        rows.append(row)
        issue_text = ",".join(issues) if issues else "-"
        blur_text = f"{blur_score:.1f}" if blur_score != "" else "-"
        luma_text = f"{mean_luma:.1f}" if mean_luma != "" else "-"
        print(f"[{status:6}] {row['file']:12} blur={blur_text:>7} luma={luma_text:>5} issues={issue_text}")

    fieldnames = [
        "index",
        "file",
        "ring",
        "angle_deg",
        "width",
        "height",
        "blur_score",
        "mean_luma",
        "clipped_ratio",
        "duplicate_of",
        "status",
        "issues",
    ]
    report_path = capture_dir / "qc_report.csv"
    with report_path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    counts = Counter(row["status"] for row in rows)
    issue_counts = Counter()
    for row in rows:
        for issue in filter(None, row["issues"].split(";")):
            issue_counts[issue] += 1

    if counts["fail"] > 0:
        dataset_status = "con_errores"
    elif counts["review"] > 0:
        dataset_status = "revisar"
    else:
        dataset_status = "listo"

    summary = {
        "object": capture_dir.name,
        "generated_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "total": len(rows),
        "ok": counts["ok"],
        "review": counts["review"],
        "fail": counts["fail"],
        "dataset_status": dataset_status,
        "issue_counts": dict(sorted(issue_counts.items())),
        "thresholds": {
            "blur_threshold": blur_threshold,
            "dark_threshold": dark_threshold,
            "bright_threshold": bright_threshold,
            "clip_threshold": clip_threshold,
            "duplicate_hamming": duplicate_hamming,
        },
    }
    summary_path = capture_dir / "qc_summary.json"
    with summary_path.open("w", encoding="utf-8") as handle:
        json.dump(summary, handle, indent=2, ensure_ascii=False)
        handle.write("\n")

    print(f"Total: {summary['total']} | ok: {summary['ok']} | revisar: {summary['review']} | error: {summary['fail']}")
    print(f"Estado del dataset: {dataset_status}")
    print(f"Reporte: {report_path}")
    print(f"Resumen: {summary_path}")
    return summary


def build_parser():
    parser = argparse.ArgumentParser(description="Control de calidad de fotos de captura")
    common.add_capture_args(parser)
    parser.add_argument("--blur-threshold", type=float, default=60.0)
    parser.add_argument("--dark-threshold", type=float, default=40.0)
    parser.add_argument("--bright-threshold", type=float, default=215.0)
    parser.add_argument("--clip-threshold", type=float, default=0.75)
    parser.add_argument("--duplicate-hamming", type=int, default=2)
    parser.add_argument("--strict", action="store_true", help="devuelve error si hay fotos para revisar")
    return parser


def main():
    args = build_parser().parse_args()
    try:
        capture_dir = common.capture_dir_from_args(args)
        summary = run_qc(
            capture_dir,
            blur_threshold=args.blur_threshold,
            dark_threshold=args.dark_threshold,
            bright_threshold=args.bright_threshold,
            clip_threshold=args.clip_threshold,
            duplicate_hamming=args.duplicate_hamming,
        )
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    if args.strict and (summary["review"] or summary["fail"]):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
