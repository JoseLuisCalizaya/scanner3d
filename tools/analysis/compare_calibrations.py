import argparse
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import visualize_result as vr

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUTPUT = REPO_ROOT / "out" / "video_captura_selfcal" / "figures" / "calibration_comparison.png"


def load_case(capture_dir, config_path):
    capture = Path(capture_dir).expanduser().resolve()
    config = vr.load_config(config_path)
    xyz, colors, _declared = vr.read_ply(capture / "cloud.ply")
    poses = vr.load_camera_poses(vr.read_csv_rows(capture / "ba_poses.csv"))
    images_dir = Path(config["images_dir"]).expanduser()
    if not images_dir.is_absolute():
        images_dir = vr.REPO_ROOT / images_dir
    return {
        "capture": capture,
        "config": config,
        "xyz": xyz,
        "colors": colors,
        "poses": poses,
        "images_dir": images_dir,
    }


def main():
    parser = argparse.ArgumentParser(
        description="Compara frame real vs nube proyectada: linea base vs calibracion candidata"
    )
    parser.add_argument("--baseline-dir", default=str(REPO_ROOT / "out" / "video_captura"))
    parser.add_argument("--baseline-config", default=str(REPO_ROOT / "config" / "video_captura.json"))
    parser.add_argument(
        "--candidate-dir", default=str(REPO_ROOT / "out" / "video_captura_selfcal")
    )
    parser.add_argument(
        "--candidate-config", default=str(REPO_ROOT / "config" / "video_captura.json")
    )
    parser.add_argument(
        "--views", nargs="+", default=["img_020.jpg", "img_017.jpg"], help="frames reales a comparar"
    )
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT))
    args = parser.parse_args()

    baseline = load_case(args.baseline_dir, args.baseline_config)
    candidate = load_case(args.candidate_dir, args.candidate_config)
    output_path = Path(args.output).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    fig, axes = plt.subplots(
        len(args.views), 3, figsize=(18, 5.6 * len(args.views)), squeeze=False
    )
    for row_index, view in enumerate(args.views):
        image_path = baseline["images_dir"] / view
        if not image_path.is_file():
            raise FileNotFoundError(str(image_path))
        image = plt.imread(str(image_path))

        original_axis = axes[row_index][0]
        original_axis.imshow(image)
        original_axis.set_title(f"Frame real: {view}")
        original_axis.axis("off")

        for column_index, (case, label) in enumerate(
            [(baseline, "Linea base (K=600)"), (candidate, "Self-cal (K~622)")], start=1
        ):
            if view not in case["poses"]:
                raise ValueError(f"{view} no tiene pose en {case['capture']}")
            rotation, translation = case["poses"][view]
            u, v, inside = vr.project_points(
                case["xyz"], rotation, translation, case["config"]
            )
            axis = axes[row_index][column_index]
            axis.imshow(image, alpha=0.45)
            axis.scatter(
                u[inside],
                v[inside],
                c=case["colors"][inside],
                s=14,
                linewidths=0,
                alpha=0.95,
            )
            axis.set_xlim(0, image.shape[1])
            axis.set_ylim(image.shape[0], 0)
            axis.set_aspect("equal")
            axis.set_title(
                f"{label}: {int(np.count_nonzero(inside))} puntos | "
                f"{len(case['xyz'])} en nube"
            )
            axis.axis("off")

    fig.suptitle(
        "scanner3d | frame real vs nube proyectada: linea base vs autocalibracion",
        fontsize=14,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(output_path, dpi=145)
    plt.close(fig)
    print(f"comparacion: {output_path}")


if __name__ == "__main__":
    main()
