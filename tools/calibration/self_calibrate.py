import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CAPTURE_DIR = REPO_ROOT / "out" / "video_captura"
DEFAULT_CONFIG = REPO_ROOT / "config" / "video_captura.json"
DEFAULT_OUTPUT = REPO_ROOT / "calibration" / "camera_calibration_guess.json"
PARAM_NAMES = ["fx", "fy", "cx", "cy", "k1", "k2", "k3", "p1", "p2"]


def read_ply_positions(path):
    lines = Path(path).read_text(encoding="utf-8").splitlines()
    if not lines or lines[0].strip() != "ply":
        raise ValueError("PLY invalido")
    header_end = lines.index("end_header")
    rows = []
    for line in lines[header_end + 1 :]:
        if line.strip():
            values = line.split()
            rows.append([float(values[0]), float(values[1]), float(values[2])])
    if not rows:
        raise ValueError("PLY vacio")
    return np.asarray(rows, dtype=float)


def read_csv_rows(path):
    with Path(path).open("r", encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def read_initial_intrinsics(config_path):
    config = json.loads(Path(config_path).read_text(encoding="utf-8"))
    calibration_file = str(config.get("calibration_file", "")).strip()
    if calibration_file:
        calibration_path = Path(calibration_file).expanduser()
        if not calibration_path.is_absolute():
            calibration_path = REPO_ROOT / calibration_path
        if calibration_path.is_file():
            calibration = json.loads(calibration_path.read_text(encoding="utf-8"))
            for name in ["image_width", "image_height"] + PARAM_NAMES:
                if name in calibration:
                    config[name] = calibration[name]
    return config


def exp_so3(omega):
    theta = float(np.linalg.norm(omega))
    K = np.array(
        [[0.0, -omega[2], omega[1]], [omega[2], 0.0, -omega[0]], [-omega[1], omega[0], 0.0]],
        dtype=float,
    )
    if theta < 1.0e-12:
        return np.eye(3) + K + 0.5 * (K @ K)
    a = math.sin(theta) / theta
    b = (1.0 - math.cos(theta)) / (theta * theta)
    return np.eye(3) + a * K + b * (K @ K)


class Problem:
    def __init__(self, capture_dir, config_path, optimize, huber_delta, fixed_image):
        self.config = read_initial_intrinsics(config_path)
        self.capture_dir = Path(capture_dir).expanduser().resolve()
        self.optimize = optimize
        self.huber_delta = float(huber_delta)
        self.param_index = {name: index for index, name in enumerate(optimize)}

        self.points = read_ply_positions(self.capture_dir / "cloud.ply")
        pose_rows = read_csv_rows(self.capture_dir / "ba_poses.csv")
        self.pose_names = []
        rotations = []
        translations = []
        for row in pose_rows:
            if row.get("registered") != "1":
                continue
            try:
                values = [float(row[f"r{i}{j}"]) for i in range(3) for j in range(3)]
                rotation = np.asarray(values, dtype=float).reshape(3, 3)
                translation = np.array(
                    [float(row["tx"]), float(row["ty"]), float(row["tz"])], dtype=float
                )
            except (KeyError, ValueError):
                continue
            self.pose_names.append(row.get("image", ""))
            rotations.append(rotation)
            translations.append(translation)
        self.R = np.asarray(rotations, dtype=float)
        self.t = np.asarray(translations, dtype=float)
        self.image_index = {name: index for index, name in enumerate(self.pose_names)}

        if fixed_image is None:
            summary_path = self.capture_dir / "sfm_summary.json"
            if summary_path.is_file():
                summary = json.loads(summary_path.read_text(encoding="utf-8"))
                fixed_image = summary.get("initial_pair", {}).get("image_a")
        if fixed_image not in self.image_index:
            fixed_image = self.pose_names[0]
        self.fixed_image = fixed_image
        self.fixed_index = self.image_index[fixed_image]
        self.free_images = [
            index for index in range(len(self.pose_names)) if index != self.fixed_index
        ]
        self.free_slot = [-1] * len(self.pose_names)
        for slot, image_idx in enumerate(self.free_images):
            self.free_slot[image_idx] = slot
        self.free_camera_count = len(self.free_images)
        self.intrinsic_offset = 6 * self.free_camera_count
        self.global_size = self.intrinsic_offset + len(self.optimize)

        observation_rows = read_csv_rows(self.capture_dir / "ba_observations.csv")
        points_idx = []
        images_idx = []
        pixels = []
        slots = []
        for row in observation_rows:
            name = row.get("image", "")
            if name not in self.image_index:
                continue
            try:
                point_id = int(row["point_id"])
                u = float(row["u"])
                v = float(row["v"])
            except (KeyError, ValueError):
                continue
            if point_id < 0 or point_id >= len(self.points):
                continue
            image_idx = self.image_index[name]
            points_idx.append(point_id)
            images_idx.append(image_idx)
            pixels.append([u, v])
            slots.append(self.free_slot[image_idx])
        self.op = np.asarray(points_idx, dtype=np.int64)
        self.oi = np.asarray(images_idx, dtype=np.int64)
        self.uv = np.asarray(pixels, dtype=float)
        self.slots = np.asarray(slots, dtype=np.int64)
        self.observation_count = len(self.op)
        self.point_count = len(self.points)
        if self.observation_count == 0:
            raise ValueError("no hay observaciones para autocalibrar")

    def project(self, R, t, X, intr):
        camera_points = np.einsum("mij,mj->mi", R[self.oi], X[self.op]) + t[self.oi]
        depths = camera_points[:, 2]
        if not np.all(np.isfinite(camera_points)) or np.any(depths <= 1.0e-9):
            return None
        x = camera_points[:, 0] / depths
        y = camera_points[:, 1] / depths
        r2 = x * x + y * y
        r4 = r2 * r2
        r6 = r4 * r2
        radial = 1.0 + intr["k1"] * r2 + intr["k2"] * r4 + intr["k3"] * r6
        xd = x * radial + 2.0 * intr["p1"] * x * y + intr["p2"] * (r2 + 2.0 * x * x)
        yd = y * radial + intr["p1"] * (r2 + 2.0 * y * y) + 2.0 * intr["p2"] * x * y
        u = intr["fx"] * xd + intr["cx"]
        v = intr["fy"] * yd + intr["cy"]
        residual = np.stack([u - self.uv[:, 0], v - self.uv[:, 1]], axis=1)
        return camera_points, depths, x, y, r2, r4, r6, radial, xd, yd, residual

    def evaluate(self, R, t, X, intr):
        result = self.project(R, t, X, intr)
        if result is None:
            return None
        residual = result[-1]
        if not np.all(np.isfinite(residual)):
            return None
        norm = np.hypot(residual[:, 0], residual[:, 1])
        delta = self.huber_delta
        cost = np.sum(np.where(norm <= delta, 0.5 * norm * norm, delta * (norm - 0.5 * delta)))
        return {
            "cost": float(cost),
            "mean": float(norm.mean()),
            "rms": float(np.sqrt(np.mean(norm * norm))),
            "median": float(np.median(norm)),
            "max": float(norm.max()),
        }

    def build_linear_system(self, R, t, X, intr):
        projected = self.project(R, t, X, intr)
        if projected is None:
            return None
        camera_points, depths, x, y, r2, r4, r6, radial, xd, yd, residual = projected
        inv_depth = 1.0 / depths
        norm = np.hypot(residual[:, 0], residual[:, 1])
        weight = np.where(
            norm <= self.huber_delta,
            1.0,
            self.huber_delta / np.maximum(norm, 1.0e-12),
        )

        slope = (
            intr["k1"]
            + 2.0 * intr["k2"] * r2
            + 3.0 * intr["k3"] * r4
        )
        dxd_dx = (
            radial
            + 2.0 * x * x * slope
            + 2.0 * intr["p1"] * y
            + 6.0 * intr["p2"] * x
        )
        dxd_dy = (
            2.0 * x * y * slope
            + 2.0 * intr["p1"] * x
            + 2.0 * intr["p2"] * y
        )
        dyd_dx = dxd_dy
        dyd_dy = (
            radial
            + 2.0 * y * y * slope
            + 6.0 * intr["p1"] * y
            + 2.0 * intr["p2"] * x
        )

        pixel_jacobian = np.empty((self.observation_count, 2, 2))
        pixel_jacobian[:, 0, 0] = intr["fx"] * dxd_dx
        pixel_jacobian[:, 0, 1] = intr["fx"] * dxd_dy
        pixel_jacobian[:, 1, 0] = intr["fy"] * dyd_dx
        pixel_jacobian[:, 1, 1] = intr["fy"] * dyd_dy

        normalized_jacobian = np.zeros((self.observation_count, 2, 3))
        normalized_jacobian[:, 0, 0] = inv_depth
        normalized_jacobian[:, 0, 2] = -camera_points[:, 0] * inv_depth * inv_depth
        normalized_jacobian[:, 1, 1] = inv_depth
        normalized_jacobian[:, 1, 2] = -camera_points[:, 1] * inv_depth * inv_depth
        point_projection_jacobian = np.einsum(
            "mij,mjk->mik", pixel_jacobian, normalized_jacobian
        )
        rotated = np.einsum("mij,mj->mi", R[self.oi], X[self.op])
        skew = np.zeros((self.observation_count, 3, 3))
        skew[:, 0, 1] = -rotated[:, 2]
        skew[:, 0, 2] = rotated[:, 1]
        skew[:, 1, 0] = rotated[:, 2]
        skew[:, 1, 2] = -rotated[:, 0]
        skew[:, 2, 0] = -rotated[:, 1]
        skew[:, 2, 1] = rotated[:, 0]
        Jrot = -np.einsum("mij,mjk->mik", point_projection_jacobian, skew)
        Jc = np.concatenate([Jrot, point_projection_jacobian], axis=2)
        Jp = np.einsum("mij,mjk->mik", point_projection_jacobian, R[self.oi])

        Ji = np.zeros((self.observation_count, 2, len(self.optimize)))
        for name, index in self.param_index.items():
            if name == "fx":
                Ji[:, 0, index] = xd
            elif name == "fy":
                Ji[:, 1, index] = yd
            elif name == "cx":
                Ji[:, 0, index] = 1.0
            elif name == "cy":
                Ji[:, 1, index] = 1.0
            elif name == "k1":
                Ji[:, 0, index] = intr["fx"] * x * r2
                Ji[:, 1, index] = intr["fy"] * y * r2
            elif name == "k2":
                Ji[:, 0, index] = intr["fx"] * x * r4
                Ji[:, 1, index] = intr["fy"] * y * r4
            elif name == "k3":
                Ji[:, 0, index] = intr["fx"] * x * r6
                Ji[:, 1, index] = intr["fy"] * y * r6
            elif name == "p1":
                Ji[:, 0, index] = intr["fx"] * 2.0 * x * y
                Ji[:, 1, index] = intr["fy"] * (r2 + 2.0 * y * y)
            elif name == "p2":
                Ji[:, 0, index] = intr["fx"] * (r2 + 2.0 * x * x)
                Ji[:, 1, index] = intr["fy"] * 2.0 * x * y

        G = self.global_size
        Hgg = np.zeros((G, G), dtype=float)
        gg = np.zeros(G, dtype=float)
        Hpp = np.zeros((self.point_count, 3, 3), dtype=float)
        gp = np.zeros((self.point_count, 3), dtype=float)
        cross = np.zeros((self.point_count, G, 3), dtype=float)
        intrinsic_offset = self.intrinsic_offset
        intrinsic_count = len(self.optimize)

        for m in range(self.observation_count):
            point_id = self.op[m]
            slot = self.slots[m]
            w = weight[m]
            residual_m = residual[m]
            Jp_m = Jp[m]
            Jc_m = Jc[m]
            Hpp[point_id] += (Jp_m.T @ Jp_m) * w
            gp[point_id] += (Jp_m.T @ residual_m) * w
            if slot >= 0:
                offset = 6 * slot
                Hgg[offset : offset + 6, offset : offset + 6] += (Jc_m.T @ Jc_m) * w
                gg[offset : offset + 6] += (Jc_m.T @ residual_m) * w
                cross[point_id, offset : offset + 6, :] += (Jc_m.T @ Jp_m) * w
            if intrinsic_count > 0:
                Ji_m = Ji[m]
                Hgg[intrinsic_offset:, intrinsic_offset:] += (Ji_m.T @ Ji_m) * w
                gg[intrinsic_offset:] += (Ji_m.T @ residual_m) * w
                cross[point_id, intrinsic_offset:, :] += (Ji_m.T @ Jp_m) * w
                if slot >= 0:
                    offset = 6 * slot
                    Hgg[offset : offset + 6, intrinsic_offset:] += (Jc_m.T @ Ji_m) * w
                    Hgg[intrinsic_offset:, offset : offset + 6] += (Ji_m.T @ Jc_m) * w
        return Hgg, gg, Hpp, gp, cross

    def solve_step(self, system, gp, lambda_):
        Hgg, gg, Hpp, _, cross = system
        G = self.global_size
        Hgg_damped = Hgg.copy()
        diagonal_g = np.maximum(np.diag(Hgg), 1.0e-6)
        index_g = np.arange(G)
        Hgg_damped[index_g, index_g] += lambda_ * diagonal_g

        Hpp_damped = Hpp.copy()
        diagonal_p = np.maximum(
            Hpp[:, np.arange(3), np.arange(3)], 1.0e-6
        )
        Hpp_damped[:, np.arange(3), np.arange(3)] += lambda_ * diagonal_p
        try:
            Hpp_inverse = np.linalg.inv(Hpp_damped)
        except np.linalg.LinAlgError:
            return None
        if not np.all(np.isfinite(Hpp_inverse)):
            return None
        Hpp_inv_gp = np.einsum("pij,pj->pi", Hpp_inverse, gp)
        tmp = np.einsum("pgi,pij->pgj", cross, Hpp_inverse)
        S = Hgg_damped - np.einsum("pgi,phi->gh", tmp, cross)
        rhs = -gg + np.einsum("pgi,pi->g", cross, Hpp_inv_gp)
        try:
            delta_g = np.linalg.solve(S, rhs)
        except np.linalg.LinAlgError:
            return None
        if not np.all(np.isfinite(delta_g)):
            return None
        rhs_points = gp + np.einsum("pgi,g->pi", cross, delta_g)
        delta_p = -np.einsum("pij,pj->pi", Hpp_inverse, rhs_points)
        if not np.all(np.isfinite(delta_p)):
            return None
        return delta_g, delta_p

    def apply_delta(self, delta_g, delta_p, R, t, X, intr):
        R_new = R.copy()
        t_new = t.copy()
        X_new = X + delta_p
        intr_new = dict(intr)
        for slot, image_idx in enumerate(self.free_images):
            offset = 6 * slot
            R_new[image_idx] = exp_so3(delta_g[offset : offset + 3]) @ R[image_idx]
            t_new[image_idx] = t[image_idx] + delta_g[offset + 3 : offset + 6]
        for name, index in self.param_index.items():
            intr_new[name] = intr[name] + float(delta_g[self.intrinsic_offset + index])
        if not math.isfinite(intr_new["fx"]) or not math.isfinite(intr_new["fy"]):
            return None
        if intr_new["fx"] <= 1.0 or intr_new["fy"] <= 1.0:
            return None
        for name in ["cx", "cy", "k1", "k2", "k3", "p1", "p2"]:
            if not math.isfinite(intr_new[name]):
                return None
        return R_new, t_new, X_new, intr_new


def run_self_calibration(
    capture_dir,
    config_path,
    output_path,
    optimize,
    huber_delta,
    max_iterations,
    tolerance,
    lambda_initial,
    lambda_factor,
    fixed_image,
    verbose,
):
    optimize_list = [item.strip() for item in optimize.split(",") if item.strip()]
    invalid = [name for name in optimize_list if name not in PARAM_NAMES]
    if invalid:
        raise ValueError(f"parametros no soportados: {', '.join(invalid)}")
    if not optimize_list:
        raise ValueError("indicar al menos un parametro en --optimize")
    problem = Problem(capture_dir, config_path, optimize_list, huber_delta, fixed_image)
    initial_intrinsics = {
        name: float(problem.config.get(name, 0.0))
        for name in ["fx", "fy", "cx", "cy", "k1", "k2", "k3", "p1", "p2"]
    }
    current_intrinsics = dict(initial_intrinsics)
    current_R = problem.R.copy()
    current_t = problem.t.copy()
    current_X = problem.points.copy()
    current = problem.evaluate(current_R, current_t, current_X, current_intrinsics)
    if current is None:
        raise RuntimeError("la reconstruccion inicial no es valida para autocalibrar")
    initial = dict(current)
    lambda_value = float(lambda_initial)
    converged = False
    iterations = 0
    history = [(0, current["cost"], current["mean"])]
    print(
        f"observaciones={problem.observation_count} puntos={problem.point_count} "
        f"camaras={len(problem.pose_names)} fija={problem.fixed_image}"
    )
    print(
        "inicial: "
        + " ".join(f"{name}={current_intrinsics[name]:.6g}" for name in PARAM_NAMES)
        + f" mean={current['mean']:.4f} rms={current['rms']:.4f}"
    )

    for iteration in range(max_iterations):
        system = problem.build_linear_system(
            current_R, current_t, current_X, current_intrinsics
        )
        if system is None:
            break
        Hgg, gg, Hpp, gp, cross = system
        accepted = False
        for _attempt in range(8):
            step = problem.solve_step((Hgg, gg, Hpp, gp, cross), gp, lambda_value)
            if step is None:
                lambda_value *= lambda_factor
                continue
            delta_g, delta_p = step
            candidate = problem.apply_delta(
                delta_g, delta_p, current_R, current_t, current_X, current_intrinsics
            )
            if candidate is None:
                lambda_value *= lambda_factor
                continue
            R_new, t_new, X_new, intr_new = candidate
            evaluation = problem.evaluate(R_new, t_new, X_new, intr_new)
            if evaluation is None or evaluation["cost"] >= current["cost"]:
                lambda_value *= lambda_factor
                if lambda_value > 1.0e12:
                    break
                continue
            previous_cost = current["cost"]
            current_R, current_t, current_X, current_intrinsics = R_new, t_new, X_new, intr_new
            current = evaluation
            iterations += 1
            history.append((iterations, current["cost"], current["mean"]))
            lambda_value = max(lambda_value / lambda_factor, 1.0e-9)
            if verbose:
                print(
                    f"iter {iterations}: cost={current['cost']:.4f} mean={current['mean']:.4f} "
                    + " ".join(
                        f"{name}={current_intrinsics[name]:.6g}" for name in optimize_list
                    )
                )
            relative = (previous_cost - current["cost"]) / max(1.0, abs(previous_cost))
            if relative < tolerance:
                converged = True
            accepted = True
            break
        if not accepted or converged:
            break

    output = {
        "source": "self_calibration_from_test_reconstruction",
        "note": "calibracion aproximada por autocalibracion; no reemplaza un tablero real",
        "image_width": int(problem.config.get("image_width", 800)),
        "image_height": int(problem.config.get("image_height", 600)),
        "fx": float(current_intrinsics["fx"]),
        "fy": float(current_intrinsics["fy"]),
        "cx": float(current_intrinsics["cx"]),
        "cy": float(current_intrinsics["cy"]),
        "k1": float(current_intrinsics["k1"]),
        "k2": float(current_intrinsics["k2"]),
        "k3": float(current_intrinsics["k3"]),
        "p1": float(current_intrinsics["p1"]),
        "p2": float(current_intrinsics["p2"]),
        "rms_reprojection_error_px": float(current["rms"]),
        "mean_reprojection_error_px": float(current["mean"]),
        "median_reprojection_error_px": float(current["median"]),
        "max_reprojection_error_px": float(current["max"]),
        "initial_mean_reprojection_error_px": float(initial["mean"]),
        "initial_rms_reprojection_error_px": float(initial["rms"]),
        "optimized_params": ",".join(optimize_list),
        "iterations": int(iterations),
        "converged": 1 if converged else 0,
        "num_observations": int(problem.observation_count),
        "num_points": int(problem.point_count),
        "num_registered_images": int(len(problem.pose_names)),
        "fixed_image": problem.fixed_image,
    }
    output_path = Path(output_path).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(output, indent=2) + "\n", encoding="utf-8")

    print("final:")
    for name in PARAM_NAMES:
        print(f"  {name}={current_intrinsics[name]:.6f}")
    print(f"  mean={current['mean']:.4f} px rms={current['rms']:.4f} px")
    print(f"  iteraciones={iterations} convergido={'si' if converged else 'no'}")
    print(f"archivo: {output_path}")
    return output


def main():
    parser = argparse.ArgumentParser(
        description="Autocalibracion aproximada usando la reconstruccion del primer test"
    )
    parser.add_argument("--capture-dir", default=str(DEFAULT_CAPTURE_DIR))
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT))
    parser.add_argument(
        "--optimize",
        default="fx,k1",
        help="parametros separados por coma: fx,fy,cx,cy,k1,k2,k3,p1,p2",
    )
    parser.add_argument("--huber-delta", type=float, default=2.0)
    parser.add_argument("--max-iterations", type=int, default=25)
    parser.add_argument("--tolerance", type=float, default=1.0e-4)
    parser.add_argument("--lambda-initial", type=float, default=1.0e-3)
    parser.add_argument("--lambda-factor", type=float, default=10.0)
    parser.add_argument("--fixed-image", default=None)
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args()
    try:
        run_self_calibration(
            args.capture_dir,
            args.config,
            args.output,
            args.optimize,
            args.huber_delta,
            args.max_iterations,
            args.tolerance,
            args.lambda_initial,
            args.lambda_factor,
            args.fixed_image,
            args.verbose,
        )
    except Exception as exc:
        raise SystemExit(f"Error: {exc}")


if __name__ == "__main__":
    main()
