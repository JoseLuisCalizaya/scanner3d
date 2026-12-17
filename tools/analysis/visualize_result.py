import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CAPTURE_DIR = REPO_ROOT / "out" / "video_captura"


def read_ply(path):
    lines = Path(path).read_text(encoding="utf-8").splitlines()
    if not lines or lines[0].strip() != "ply":
        raise ValueError("PLY invalido: falta cabecera ply")
    try:
        header_end = lines.index("end_header")
    except ValueError as exc:
        raise ValueError("PLY invalido: falta end_header") from exc
    declared = None
    for line in lines[:header_end]:
        if line.startswith("element vertex "):
            declared = int(line.split()[2])
    rows = []
    for line in lines[header_end + 1 :]:
        if not line.strip():
            continue
        values = [float(value) for value in line.split()]
        if len(values) != 6:
            raise ValueError("PLY invalido: se esperaban 6 columnas por vertice")
        rows.append(values)
    if not rows:
        raise ValueError("PLY vacio")
    if declared is not None and declared != len(rows):
        raise ValueError(f"PLY invalido: cabecera declara {declared} vertices, hay {len(rows)}")
    data = np.asarray(rows, dtype=float)
    colors = np.clip(data[:, 3:6] / 255.0, 0.0, 1.0)
    return data[:, 0:3], colors, declared


def nearest_neighbor_distances(xyz):
    count = xyz.shape[0]
    if count < 2:
        return np.zeros(count)
    diff = xyz[:, None, :] - xyz[None, :, :]
    distances = np.sqrt(np.sum(diff * diff, axis=2))
    np.fill_diagonal(distances, np.inf)
    return np.min(distances, axis=1)


def analyze_cloud(xyz, declared, metrics):
    nn = nearest_neighbor_distances(xyz)
    median = float(np.median(nn))
    mad = float(np.median(np.abs(nn - median)))
    threshold = median + 6.0 * mad if mad > 0.0 else median * 3.0
    outliers = np.where(nn > threshold)[0]
    return {
        "vertices_declared": int(declared) if declared is not None else len(xyz),
        "vertices_read": int(len(xyz)),
        "points_colored": int(metrics.get("points_colored", 0)),
        "bbox_min": [float(value) for value in np.min(xyz, axis=0)],
        "bbox_max": [float(value) for value in np.max(xyz, axis=0)],
        "robust_bbox_p02": [float(value) for value in np.percentile(xyz, 2.0, axis=0)],
        "robust_bbox_p98": [float(value) for value in np.percentile(xyz, 98.0, axis=0)],
        "nearest_neighbor_median": median,
        "nearest_neighbor_mad": mad,
        "outlier_threshold": threshold,
        "outlier_count": int(len(outliers)),
        "outlier_fraction": float(len(outliers) / len(xyz)),
        "outlier_indices": [int(index) for index in outliers],
        "images_registered": metrics.get("images_registered"),
        "total_images": metrics.get("total_images"),
        "ba_final_mean_reprojection_error_px": metrics.get("ba", {}).get(
            "final_mean_reprojection_error_px"
        ),
    }


def robust_limits(xyz, low_percentile=2.0, high_percentile=98.0):
    low = np.percentile(xyz, low_percentile, axis=0)
    high = np.percentile(xyz, high_percentile, axis=0)
    span = np.maximum(high - low, 1.0e-6)
    return low - 0.08 * span, high + 0.08 * span


def setup_3d_axes(ax, limits, title, elev, azim):
    low, high = limits
    span = np.maximum(high - low, 1.0e-6)
    ax.set_xlim(low[0], high[0])
    ax.set_ylim(low[1], high[1])
    ax.set_zlim(low[2], high[2])
    ax.set_box_aspect(tuple(span))
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(title)
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.set_zlabel("z")


def plot_cloud(xyz, colors, metrics, output_path):
    full_limits = (np.min(xyz, axis=0), np.max(xyz, axis=0))
    zoom_limits = robust_limits(xyz)
    views = [
        ("Todos los puntos - vista 1", full_limits, 18, -60),
        ("Zoom robusto - vista 1", zoom_limits, 18, -60),
        ("Zoom robusto - vista 2", zoom_limits, 5, -100),
        ("Zoom robusto - vista 3", zoom_limits, 20, 35),
    ]
    fig = plt.figure(figsize=(13, 10))
    point_size = 4 if len(xyz) > 1500 else 7
    for index, (title, limits, elev, azim) in enumerate(views, start=1):
        ax = fig.add_subplot(2, 2, index, projection="3d")
        ax.scatter(
            xyz[:, 0],
            xyz[:, 1],
            xyz[:, 2],
            c=colors,
            s=point_size,
            depthshade=False,
            linewidths=0,
        )
        setup_3d_axes(ax, limits, title, elev, azim)
    fig.suptitle(
        f"scanner3d cloud | {len(xyz)} puntos | "
        f"{metrics.get('images_registered', '?')}/{metrics.get('total_images', '?')} imagenes | "
        f"error BA {metrics.get('ba', {}).get('final_mean_reprojection_error_px', 0.0):.3f} px",
        fontsize=13,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(output_path, dpi=150)
    plt.close(fig)


def plot_cloud_demo(xyz, colors, nn_distances, threshold, output_path):
    visible_mask = nn_distances <= threshold
    visible_xyz = xyz[visible_mask]
    visible_colors = colors[visible_mask]
    hidden_count = int(len(xyz) - len(visible_xyz))
    if len(visible_xyz) == 0:
        raise ValueError("no hay puntos visibles para la demo")

    low = np.percentile(visible_xyz, 5.0, axis=0)
    high = np.percentile(visible_xyz, 95.0, axis=0)
    span = np.maximum(high - low, 1.0e-6)
    limits = (low - 0.06 * span, high + 0.06 * span)

    views = [
        ("Vista principal", 18, -60),
        ("Vista posterior", 18, 120),
        ("Vista superior", 70, -90),
        ("Vista lateral", 5, -100),
    ]
    background = "#0b0e14"
    fig = plt.figure(figsize=(12, 10), facecolor=background)
    point_size = 24 if len(visible_xyz) > 800 else 32
    for index, (title, elev, azim) in enumerate(views, start=1):
        ax = fig.add_subplot(2, 2, index, projection="3d", facecolor=background)
        ax.scatter(
            visible_xyz[:, 0],
            visible_xyz[:, 1],
            visible_xyz[:, 2],
            c=visible_colors,
            s=point_size,
            depthshade=False,
            linewidths=0,
            alpha=0.95,
        )
        setup_3d_axes(ax, limits, "", elev, azim)
        ax.set_axis_off()
        ax.set_title(title, color="#e6edf3", fontsize=12, pad=-8)
    fig.suptitle(
        "scanner3d | nube coloreada | demo visual\n"
        f"{len(visible_xyz)} puntos | {hidden_count} outliers extremos ocultos para la grafica "
        f"(nn > {threshold:.1f}) | vistas enfocadas",
        color="#f0f6fc",
        fontsize=14,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(output_path, dpi=170, facecolor=background, bbox_inches="tight")
    plt.close(fig)
    return len(visible_xyz), hidden_count


def read_csv_rows(path):
    if not Path(path).is_file():
        return []
    with Path(path).open("r", encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def camera_centers(rows):
    centers = {}
    for row in rows:
        if row.get("registered") != "1":
            continue
        name = row.get("image", "")
        try:
            center = np.array(
                [
                    float(row["center_x"]),
                    float(row["center_y"]),
                    float(row["center_z"]),
                ],
                dtype=float,
            )
        except (KeyError, ValueError):
            continue
        centers[name] = center
    return centers


def sorted_names(names):
    def key(name):
        digits = "".join(character for character in name if character.isdigit())
        return (int(digits) if digits else 0, name)

    return sorted(names, key=key)


def draw_camera_path(ax, centers, title, limits, elev=20, azim=-60):
    names = sorted_names(centers.keys())
    if names:
        points = np.vstack([centers[name] for name in names])
        ax.plot(points[:, 0], points[:, 1], points[:, 2], "-", color="#4c78a8", linewidth=1.5)
        sizes = [15 + 2 * index for index in range(len(names))]
        ax.scatter(
            points[:, 0],
            points[:, 1],
            points[:, 2],
            c="#f58518",
            s=sizes,
            depthshade=False,
        )
        ax.scatter(
            points[:1, 0],
            points[:1, 1],
            points[:1, 2],
            c="#54a24b",
            s=90,
            marker="*",
            depthshade=False,
            label="primera camara",
        )
        ax.text(points[0, 0], points[0, 1], points[0, 2], f"  {names[0]}", fontsize=8)
        ax.text(points[-1, 0], points[-1, 1], points[-1, 2], f"  {names[-1]}", fontsize=8)
    setup_3d_axes(ax, limits, title, elev, azim)


def plot_camera_trajectory(sfm_rows, ba_rows, output_path):
    sfm_centers = camera_centers(sfm_rows)
    ba_centers = camera_centers(ba_rows)
    all_points = []
    for centers in (sfm_centers, ba_centers):
        if centers:
            all_points.append(np.vstack(list(centers.values())))
    if not all_points:
        raise ValueError("no hay centros de camara registrados para graficar")
    merged = np.vstack(all_points)
    low = np.min(merged, axis=0)
    high = np.max(merged, axis=0)
    span = np.maximum(high - low, 1.0e-6)
    limits = (low - 0.15 * span, high + 0.15 * span)

    fig = plt.figure(figsize=(13, 6))
    ax_before = fig.add_subplot(1, 2, 1, projection="3d")
    draw_camera_path(
        ax_before,
        sfm_centers,
        f"Antes de BA ({len(sfm_centers)} camaras)",
        limits,
    )
    ax_after = fig.add_subplot(1, 2, 2, projection="3d")
    draw_camera_path(
        ax_after,
        ba_centers,
        f"Despues de BA ({len(ba_centers)} camaras)",
        limits,
    )
    fig.suptitle("Trayectoria de camaras registradas", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(output_path, dpi=150)
    plt.close(fig)


def load_config(config_path):
    return json.loads(Path(config_path).read_text(encoding="utf-8"))


def load_camera_poses(rows):
    poses = {}
    for row in rows:
        if row.get("registered") != "1":
            continue
        try:
            values = [float(row[f"r{row_index}{column_index}"]) for row_index in range(3) for column_index in range(3)]
            rotation = np.asarray(values, dtype=float).reshape(3, 3)
            translation = np.array(
                [float(row["tx"]), float(row["ty"]), float(row["tz"])], dtype=float
            )
        except (KeyError, ValueError):
            continue
        poses[row.get("image", "")] = (rotation, translation)
    return poses


def project_points(xyz, rotation, translation, config):
    camera_points = xyz @ rotation.T + translation
    depths = camera_points[:, 2]
    valid = depths > 1.0e-6
    u = np.full(len(xyz), np.nan)
    v = np.full(len(xyz), np.nan)
    u[valid] = config["fx"] * camera_points[valid, 0] / depths[valid] + config["cx"]
    v[valid] = config["fy"] * camera_points[valid, 1] / depths[valid] + config["cy"]
    inside = (
        valid
        & (u >= 0.0)
        & (u < config["image_width"])
        & (v >= 0.0)
        & (v < config["image_height"])
    )
    return u, v, inside


def plot_projection_comparison(xyz, colors, poses, config_path, views, output_path):
    config = load_config(config_path)
    images_dir = Path(config["images_dir"]).expanduser()
    if not images_dir.is_absolute():
        images_dir = REPO_ROOT / images_dir
    counts = {}
    fig, axes = plt.subplots(
        len(views), 2, figsize=(14, 5.2 * len(views)), squeeze=False
    )
    for row_index, view in enumerate(views):
        if view not in poses:
            raise ValueError(f"vista no registrada en ba_poses.csv: {view}")
        image_path = images_dir / view
        if not image_path.is_file():
            raise FileNotFoundError(str(image_path))
        image = plt.imread(str(image_path))
        rotation, translation = poses[view]
        u, v, inside = project_points(xyz, rotation, translation, config)
        counts[view] = int(np.count_nonzero(inside))

        original_axis = axes[row_index][0]
        original_axis.imshow(image)
        original_axis.set_title(f"Original: {view}")
        original_axis.axis("off")

        overlay_axis = axes[row_index][1]
        overlay_axis.imshow(image, alpha=0.45)
        overlay_axis.scatter(
            u[inside],
            v[inside],
            c=colors[inside],
            s=18,
            linewidths=0,
            alpha=0.95,
        )
        overlay_axis.set_xlim(0, image.shape[1])
        overlay_axis.set_ylim(image.shape[0], 0)
        overlay_axis.set_aspect("equal")
        overlay_axis.set_title(f"Nube proyectada: {view} | {counts[view]} puntos en vista")
        overlay_axis.axis("off")

    fig.suptitle(
        "scanner3d | comparacion foto original vs nube 3D proyectada", fontsize=13
    )
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(output_path, dpi=150)
    plt.close(fig)
    return counts


def plot_ba_history(rows, output_path):
    if not rows:
        raise ValueError("ba_history.csv vacio o inexistente")
    iterations = [int(row["iteration"]) for row in rows]
    costs = [float(row["cost"]) for row in rows]
    errors = [float(row["mean_reprojection_error_px"]) for row in rows]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5))
    axes[0].plot(iterations, costs, marker="o", color="#4c78a8", linewidth=1.5)
    axes[0].set_title("Costo robusto de BA")
    axes[0].set_xlabel("iteracion")
    axes[0].set_ylabel("costo")
    axes[0].grid(True, alpha=0.3)
    axes[0].annotate(
        f"{costs[0]:.2f}",
        (iterations[0], costs[0]),
        textcoords="offset points",
        xytext=(5, 5),
        fontsize=8,
    )
    axes[0].annotate(
        f"{costs[-1]:.2f}",
        (iterations[-1], costs[-1]),
        textcoords="offset points",
        xytext=(-40, 10),
        fontsize=8,
    )
    axes[1].plot(iterations, errors, marker="o", color="#e45756", linewidth=1.5)
    axes[1].set_title("Error medio de reproyeccion")
    axes[1].set_xlabel("iteracion")
    axes[1].set_ylabel("error (px)")
    axes[1].grid(True, alpha=0.3)
    axes[1].annotate(
        f"{errors[0]:.3f} px",
        (iterations[0], errors[0]),
        textcoords="offset points",
        xytext=(5, 5),
        fontsize=8,
    )
    axes[1].annotate(
        f"{errors[-1]:.3f} px",
        (iterations[-1], errors[-1]),
        textcoords="offset points",
        xytext=(-55, 10),
        fontsize=8,
    )
    fig.suptitle("Historial de bundle adjustment", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(output_path, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="Genera figuras y resumen de validacion")
    parser.add_argument("--capture-dir", default=str(DEFAULT_CAPTURE_DIR))
    parser.add_argument("--out-dir", default=None)
    parser.add_argument(
        "--demo-threshold",
        type=float,
        default=3.0,
        help="distancia al vecino mas cercano para ocultar outliers solo en la figura de demo",
    )
    parser.add_argument(
        "--config",
        default=str(REPO_ROOT / "config" / "video_captura.json"),
        help="config con K y carpeta de imagenes para la comparacion de proyeccion",
    )
    parser.add_argument(
        "--views",
        nargs="+",
        default=["img_020.jpg", "img_017.jpg"],
        help="imagenes registradas para comparar original vs nube proyectada",
    )
    args = parser.parse_args()

    capture_dir = Path(args.capture_dir).expanduser().resolve()
    out_dir = (
        Path(args.out_dir).expanduser().resolve()
        if args.out_dir
        else capture_dir / "figures"
    )
    out_dir.mkdir(parents=True, exist_ok=True)

    ply_path = capture_dir / "cloud.ply"
    metrics_path = capture_dir / "metrics.json"
    if not ply_path.is_file():
        raise FileNotFoundError(str(ply_path))
    if not metrics_path.is_file():
        raise FileNotFoundError(str(metrics_path))

    metrics = json.loads(metrics_path.read_text(encoding="utf-8"))
    xyz, colors, declared = read_ply(ply_path)
    summary = analyze_cloud(xyz, declared, metrics)

    cloud_path = out_dir / "cloud_preview.png"
    demo_path = out_dir / "cloud_demo.png"
    projection_path = out_dir / "cloud_projection_comparison.png"
    trajectory_path = out_dir / "camera_trajectory.png"
    history_path = out_dir / "ba_history.png"

    poses = load_camera_poses(read_csv_rows(capture_dir / "ba_poses.csv"))
    if not poses:
        raise ValueError("no se encontraron poses en ba_poses.csv")
    projection_counts = plot_projection_comparison(
        xyz, colors, poses, args.config, args.views, projection_path
    )

    nn_distances = nearest_neighbor_distances(xyz)
    demo_visible, demo_hidden = plot_cloud_demo(
        xyz, colors, nn_distances, args.demo_threshold, demo_path
    )
    plot_cloud(xyz, colors, metrics, cloud_path)
    plot_camera_trajectory(
        read_csv_rows(capture_dir / "sfm_stats.csv"),
        read_csv_rows(capture_dir / "ba_cameras.csv"),
        trajectory_path,
    )
    plot_ba_history(read_csv_rows(capture_dir / "ba_history.csv"), history_path)

    summary_path = out_dir / "validation_summary.json"
    summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    print(f"vertices: {summary['vertices_read']} | coloreados: {summary['points_colored']}")
    print(
        "vecinos mas cercanos: mediana={:.4f} mad={:.4f} umbral={:.4f}".format(
            summary["nearest_neighbor_median"],
            summary["nearest_neighbor_mad"],
            summary["outlier_threshold"],
        )
    )
    print(
        f"posibles outliers: {summary['outlier_count']} "
        f"({100.0 * summary['outlier_fraction']:.2f}%)"
    )
    print(f"figura nube: {cloud_path}")
    print(
        f"figura demo: {demo_path} | visibles={demo_visible} | ocultos={demo_hidden} "
        f"(nn > {args.demo_threshold:.1f}, solo visualizacion)"
    )
    print(f"figura proyeccion: {projection_path}")
    for view, count in projection_counts.items():
        print(f"  vista {view}: {count} puntos proyectados dentro de la imagen")
    print(f"figura trayectoria: {trajectory_path}")
    print(f"figura historial BA: {history_path}")
    print(f"resumen validacion: {summary_path}")


if __name__ == "__main__":
    main()
