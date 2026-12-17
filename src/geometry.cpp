#include "scanner/geometry.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace scanner {
namespace {

constexpr double kPi = 3.14159265358979323846;

struct NormalizedPoints {
  Eigen::Matrix3d transform = Eigen::Matrix3d::Identity();
  std::vector<Eigen::Vector2d> points;
  bool valid = false;
};

struct Pose {
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
};

NormalizedPoints normalize_points(const std::vector<Eigen::Vector2d>& points) {
  NormalizedPoints result;
  if (points.empty()) {
    return result;
  }
  double mean_x = 0.0;
  double mean_y = 0.0;
  for (const Eigen::Vector2d& point : points) {
    mean_x += point.x();
    mean_y += point.y();
  }
  mean_x /= static_cast<double>(points.size());
  mean_y /= static_cast<double>(points.size());

  double mean_distance = 0.0;
  for (const Eigen::Vector2d& point : points) {
    mean_distance += std::hypot(point.x() - mean_x, point.y() - mean_y);
  }
  mean_distance /= static_cast<double>(points.size());
  if (mean_distance < 1.0e-12) {
    return result;
  }
  const double scale = std::sqrt(2.0) / mean_distance;
  result.transform << scale, 0.0, -scale * mean_x,
      0.0, scale, -scale * mean_y,
      0.0, 0.0, 1.0;
  result.points.resize(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    result.points[i] = (points[i] - Eigen::Vector2d(mean_x, mean_y)) * scale;
  }
  result.valid = true;
  return result;
}

bool enforce_essential(const Eigen::Matrix3d& input, Eigen::Matrix3d& output) {
  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(
      input, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d singular = Eigen::Matrix3d::Zero();
  singular(0, 0) = 1.0;
  singular(1, 1) = 1.0;
  output = svd.matrixU() * singular * svd.matrixV().transpose();
  return output.allFinite() && output.norm() > 1.0e-12;
}

bool estimate_essential_from_normalized(
    const std::vector<Eigen::Vector2d>& points1,
    const std::vector<Eigen::Vector2d>& points2,
    Eigen::Matrix3d& E) {
  if (points1.size() < 8 || points1.size() != points2.size()) {
    return false;
  }
  const NormalizedPoints norm1 = normalize_points(points1);
  const NormalizedPoints norm2 = normalize_points(points2);
  if (!norm1.valid || !norm2.valid) {
    return false;
  }

  const Eigen::Index count = static_cast<Eigen::Index>(points1.size());
  Eigen::MatrixXd design(count, 9);
  for (Eigen::Index i = 0; i < count; ++i) {
    const double x1 = norm1.points[static_cast<std::size_t>(i)].x();
    const double y1 = norm1.points[static_cast<std::size_t>(i)].y();
    const double x2 = norm2.points[static_cast<std::size_t>(i)].x();
    const double y2 = norm2.points[static_cast<std::size_t>(i)].y();
    design.row(i) << x2 * x1, x2 * y1, x2, y2 * x1, y2 * y1, y2, x1, y1, 1.0;
  }

  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(design, Eigen::ComputeFullV);
  const Eigen::VectorXd solution = svd.matrixV().col(8);
  Eigen::Matrix3d E_normalized;
  E_normalized << solution(0), solution(1), solution(2),
      solution(3), solution(4), solution(5),
      solution(6), solution(7), solution(8);

  const Eigen::Matrix3d E_raw =
      norm2.transform.transpose() * E_normalized * norm1.transform;
  return enforce_essential(E_raw, E);
}

Eigen::Matrix3d camera_matrix(const CameraIntrinsics& camera) {
  Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
  K(0, 0) = camera.fx;
  K(1, 1) = camera.fy;
  K(0, 2) = camera.cx;
  K(1, 2) = camera.cy;
  return K;
}

Eigen::Matrix3d fundamental_from_essential(
    const Eigen::Matrix3d& E,
    const CameraIntrinsics& camera) {
  const Eigen::Matrix3d K_inv = camera_matrix(camera).inverse();
  return K_inv.transpose() * E * K_inv;
}

double sampson_error_px(
    const Eigen::Matrix3d& F,
    const Eigen::Vector2d& point1,
    const Eigen::Vector2d& point2) {
  const Eigen::Vector3d x1(point1.x(), point1.y(), 1.0);
  const Eigen::Vector3d x2(point2.x(), point2.y(), 1.0);
  const Eigen::Vector3d Fx1 = F * x1;
  const Eigen::Vector3d Ftx2 = F.transpose() * x2;
  const double numerator = std::abs(x2.dot(Fx1));
  const double denominator = std::sqrt(std::max(
      Fx1.head<2>().squaredNorm() + Ftx2.head<2>().squaredNorm(), 1.0e-15));
  return numerator / denominator;
}

bool decompose_essential(const Eigen::Matrix3d& E, std::array<Pose, 4>& poses) {
  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(
      E, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d U = svd.matrixU();
  Eigen::Matrix3d V = svd.matrixV();
  if (U.determinant() < 0.0) {
    U.col(2) *= -1.0;
  }
  if (V.determinant() < 0.0) {
    V.col(2) *= -1.0;
  }
  Eigen::Matrix3d W;
  W << 0.0, -1.0, 0.0,
      1.0, 0.0, 0.0,
      0.0, 0.0, 1.0;
  const Eigen::Matrix3d R1 = U * W * V.transpose();
  const Eigen::Matrix3d R2 = U * W.transpose() * V.transpose();
  const Eigen::Vector3d t = U.col(2).normalized();
  if (!R1.allFinite() || !R2.allFinite() || !t.allFinite()) {
    return false;
  }
  poses[0] = Pose{R1, t};
  poses[1] = Pose{R1, -t};
  poses[2] = Pose{R2, t};
  poses[3] = Pose{R2, -t};
  return true;
}

double parallax_degrees(const Eigen::Vector3d& point, const Pose& pose) {
  const Eigen::Vector3d camera2_center = -pose.R.transpose() * pose.t;
  const Eigen::Vector3d ray1 = point.normalized();
  const Eigen::Vector3d ray2 = (point - camera2_center).normalized();
  const double cosine = std::clamp(ray1.dot(ray2), -1.0, 1.0);
  return std::acos(cosine) * 180.0 / kPi;
}

double median_value(std::vector<double> values) {
  if (values.empty()) {
    return 0.0;
  }
  const std::size_t middle = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(middle), values.end());
  if (values.size() % 2 == 1) {
    return values[middle];
  }
  const double upper = values[middle];
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(middle - 1), values.end());
  const double lower = values[middle - 1];
  return 0.5 * (lower + upper);
}

}  // namespace

Eigen::Vector2d distort_normalized(
    const Eigen::Vector2d& point,
    const CameraIntrinsics& camera) {
  const double x = point.x();
  const double y = point.y();
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double radial = 1.0 + camera.k1 * r2 + camera.k2 * r4 + camera.k3 * r6;
  const double xd = x * radial + 2.0 * camera.p1 * x * y +
                    camera.p2 * (r2 + 2.0 * x * x);
  const double yd = y * radial + camera.p1 * (r2 + 2.0 * y * y) +
                    2.0 * camera.p2 * x * y;
  return Eigen::Vector2d(xd, yd);
}

Eigen::Matrix2d normalized_distortion_jacobian(
    const Eigen::Vector2d& point,
    const CameraIntrinsics& camera) {
  const double x = point.x();
  const double y = point.y();
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double radial = 1.0 + camera.k1 * r2 + camera.k2 * r4 + camera.k3 * r6;
  const double slope = camera.k1 + 2.0 * camera.k2 * r2 + 3.0 * camera.k3 * r4;
  const double dxd_dx =
      radial + 2.0 * x * x * slope + 2.0 * camera.p1 * y + 6.0 * camera.p2 * x;
  const double dyd_dy =
      radial + 2.0 * y * y * slope + 6.0 * camera.p1 * y + 2.0 * camera.p2 * x;
  const double cross =
      2.0 * x * y * slope + 2.0 * camera.p1 * x + 2.0 * camera.p2 * y;
  Eigen::Matrix2d jacobian;
  jacobian << dxd_dx, cross,
      cross, dyd_dy;
  return jacobian;
}

Eigen::Vector2d pixel_to_normalized(const Point2D& point, const CameraIntrinsics& camera) {
  const Eigen::Vector2d distorted_point(
      (point.x - camera.cx) / camera.fx,
      (point.y - camera.cy) / camera.fy);
  Eigen::Vector2d normalized = distorted_point;
  for (int iteration = 0; iteration < 12; ++iteration) {
    const Eigen::Vector2d distorted = distort_normalized(normalized, camera);
    const Eigen::Vector2d error = distorted - distorted_point;
    if (error.squaredNorm() < 1.0e-24) {
      break;
    }
    const Eigen::Matrix2d jacobian = normalized_distortion_jacobian(normalized, camera);
    const double determinant = jacobian.determinant();
    if (std::abs(determinant) < 1.0e-15) {
      break;
    }
    const Eigen::Vector2d delta = jacobian.inverse() * error;
    normalized -= delta;
    if (!normalized.allFinite()) {
      break;
    }
  }
  return normalized;
}

Eigen::Vector2d normalized_to_pixel(const Eigen::Vector2d& point, const CameraIntrinsics& camera) {
  const Eigen::Vector2d distorted = distort_normalized(point, camera);
  return Eigen::Vector2d(
      camera.fx * distorted.x() + camera.cx,
      camera.fy * distorted.y() + camera.cy);
}

bool estimate_essential_8point(
    const std::vector<Eigen::Vector2d>& points1_normalized,
    const std::vector<Eigen::Vector2d>& points2_normalized,
    Eigen::Matrix3d& E) {
  return estimate_essential_from_normalized(points1_normalized, points2_normalized, E);
}

bool triangulate_dlt(
    const Eigen::Vector2d& point1_normalized,
    const Eigen::Vector2d& point2_normalized,
    const Eigen::Matrix3d& R,
    const Eigen::Vector3d& t,
    Eigen::Vector3d& point3d) {
  Eigen::Matrix<double, 3, 4> P1 = Eigen::Matrix<double, 3, 4>::Zero();
  P1.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, 3, 4> P2 = Eigen::Matrix<double, 3, 4>::Zero();
  P2.block<3, 3>(0, 0) = R;
  P2.col(3) = t;

  Eigen::Matrix4d design;
  design.row(0) = point1_normalized.x() * P1.row(2) - P1.row(0);
  design.row(1) = point1_normalized.y() * P1.row(2) - P1.row(1);
  design.row(2) = point2_normalized.x() * P2.row(2) - P2.row(0);
  design.row(3) = point2_normalized.y() * P2.row(2) - P2.row(1);

  const Eigen::JacobiSVD<Eigen::Matrix4d> svd(design, Eigen::ComputeFullV);
  const Eigen::Vector4d homogeneous = svd.matrixV().col(3);
  if (std::abs(homogeneous.w()) < 1.0e-12) {
    return false;
  }
  point3d = homogeneous.head<3>() / homogeneous.w();
  return point3d.allFinite();
}

TwoViewResult estimate_two_view_geometry(
    const std::vector<Point2D>& points1_pixels,
    const std::vector<Point2D>& points2_pixels,
    const CameraIntrinsics& camera,
    double threshold_px,
    int max_iterations,
    double confidence,
    std::uint32_t seed) {
  TwoViewResult result;
  const int count = static_cast<int>(std::min(points1_pixels.size(), points2_pixels.size()));
  if (count < 8 || threshold_px <= 0.0 || max_iterations < 1 || !(confidence > 0.0 && confidence < 1.0)) {
    return result;
  }

  std::vector<Eigen::Vector2d> pixel1(static_cast<std::size_t>(count));
  std::vector<Eigen::Vector2d> pixel2(static_cast<std::size_t>(count));
  std::vector<Eigen::Vector2d> epipolar1(static_cast<std::size_t>(count));
  std::vector<Eigen::Vector2d> epipolar2(static_cast<std::size_t>(count));
  std::vector<Eigen::Vector2d> normalized1(static_cast<std::size_t>(count));
  std::vector<Eigen::Vector2d> normalized2(static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i) {
    const std::size_t index = static_cast<std::size_t>(i);
    pixel1[index] = Eigen::Vector2d(points1_pixels[index].x, points1_pixels[index].y);
    pixel2[index] = Eigen::Vector2d(points2_pixels[index].x, points2_pixels[index].y);
    normalized1[index] = pixel_to_normalized(points1_pixels[index], camera);
    normalized2[index] = pixel_to_normalized(points2_pixels[index], camera);
    epipolar1[index] = Eigen::Vector2d(
        camera.fx * normalized1[index].x() + camera.cx,
        camera.fy * normalized1[index].y() + camera.cy);
    epipolar2[index] = Eigen::Vector2d(
        camera.fx * normalized2[index].x() + camera.cx,
        camera.fy * normalized2[index].y() + camera.cy);
  }

  std::mt19937 rng(seed);
  std::uniform_int_distribution<int> distribution(0, count - 1);
  std::vector<int> marks(static_cast<std::size_t>(count), 0);
  int stamp = 0;
  int effective_max = max_iterations;
  Eigen::Matrix3d best_E = Eigen::Matrix3d::Identity();
  std::vector<int> best_inliers;
  bool has_model = false;

  for (int iteration = 0; iteration < effective_max; ++iteration) {
    ++stamp;
    std::vector<Eigen::Vector2d> sample1(8);
    std::vector<Eigen::Vector2d> sample2(8);
    for (int k = 0; k < 8; ++k) {
      int index = 0;
      do {
        index = distribution(rng);
      } while (marks[static_cast<std::size_t>(index)] == stamp);
      marks[static_cast<std::size_t>(index)] = stamp;
      sample1[static_cast<std::size_t>(k)] = normalized1[static_cast<std::size_t>(index)];
      sample2[static_cast<std::size_t>(k)] = normalized2[static_cast<std::size_t>(index)];
    }

    Eigen::Matrix3d E;
    if (!estimate_essential_from_normalized(sample1, sample2, E)) {
      continue;
    }
    const Eigen::Matrix3d F = fundamental_from_essential(E, camera);
    std::vector<int> inliers;
    inliers.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
      const std::size_t index = static_cast<std::size_t>(i);
      if (sampson_error_px(F, epipolar1[index], epipolar2[index]) <= threshold_px) {
        inliers.push_back(i);
      }
    }
    if (!has_model || inliers.size() > best_inliers.size()) {
      has_model = true;
      best_inliers = inliers;
      best_E = E;
      const double inlier_ratio = static_cast<double>(best_inliers.size()) / count;
      if (inlier_ratio >= 1.0) {
        effective_max = std::min(effective_max, iteration + 1);
      } else {
        const double probability_all_inliers = std::pow(inlier_ratio, 8.0);
        const double probability_not_all = 1.0 - probability_all_inliers;
        if (probability_not_all > 1.0e-12 && probability_not_all < 1.0) {
          const double needed =
              std::log(1.0 - confidence) / std::log(probability_not_all);
          if (std::isfinite(needed) && needed < static_cast<double>(effective_max)) {
            const int needed_iterations =
                std::max(1, static_cast<int>(std::ceil(needed)));
            effective_max = std::max(iteration + 1, needed_iterations);
          }
        }
      }
    }
    if (iteration + 1 >= effective_max) {
      break;
    }
  }

  if (!has_model || best_inliers.size() < 8) {
    return result;
  }

  Eigen::Matrix3d final_E = best_E;
  std::vector<int> final_inliers = best_inliers;
  {
    std::vector<Eigen::Vector2d> inlier1;
    std::vector<Eigen::Vector2d> inlier2;
    inlier1.reserve(best_inliers.size());
    inlier2.reserve(best_inliers.size());
    for (const int index : best_inliers) {
      inlier1.push_back(normalized1[static_cast<std::size_t>(index)]);
      inlier2.push_back(normalized2[static_cast<std::size_t>(index)]);
    }
    Eigen::Matrix3d refined_E;
    if (estimate_essential_from_normalized(inlier1, inlier2, refined_E)) {
      const Eigen::Matrix3d refined_F = fundamental_from_essential(refined_E, camera);
      std::vector<int> refined_inliers;
      refined_inliers.reserve(static_cast<std::size_t>(count));
      for (int i = 0; i < count; ++i) {
        const std::size_t index = static_cast<std::size_t>(i);
        if (sampson_error_px(refined_F, epipolar1[index], epipolar2[index]) <= threshold_px) {
          refined_inliers.push_back(i);
        }
      }
      if (refined_inliers.size() >= 8) {
        final_E = refined_E;
        final_inliers = refined_inliers;
      }
    }
  }

  std::array<Pose, 4> poses;
  if (!decompose_essential(final_E, poses)) {
    return result;
  }

  std::size_t best_cheirality = 0;
  const Pose* best_pose = nullptr;
  std::vector<int> best_valid_indices;
  std::vector<Eigen::Vector3d> best_points;
  double best_reprojection = 0.0;
  double best_parallax = 0.0;

  for (const Pose& pose : poses) {
    std::vector<int> valid_indices;
    std::vector<Eigen::Vector3d> points;
    std::vector<double> parallax_values;
    double reprojection_sum = 0.0;
    int reprojection_count = 0;

    for (const int index_value : final_inliers) {
      const std::size_t index = static_cast<std::size_t>(index_value);
      Eigen::Vector3d point;
      if (!triangulate_dlt(normalized1[index], normalized2[index], pose.R, pose.t, point)) {
        continue;
      }
      if (point.z() <= 1.0e-9) {
        continue;
      }
      const Eigen::Vector3d point2 = pose.R * point + pose.t;
      if (point2.z() <= 1.0e-9) {
        continue;
      }
      const Eigen::Vector2d projected1 =
          normalized_to_pixel(point.head<2>() / point.z(), camera);
      const Eigen::Vector2d projected2 =
          normalized_to_pixel(point2.head<2>() / point2.z(), camera);
      const double error1 = (projected1 - pixel1[index]).norm();
      const double error2 = (projected2 - pixel2[index]).norm();
      if (!std::isfinite(error1) || !std::isfinite(error2)) {
        continue;
      }
      reprojection_sum += error1 + error2;
      reprojection_count += 2;
      valid_indices.push_back(index_value);
      points.push_back(point);
      parallax_values.push_back(parallax_degrees(point, pose));
    }

    if (valid_indices.size() > best_cheirality) {
      best_cheirality = valid_indices.size();
      best_pose = &pose;
      best_valid_indices = std::move(valid_indices);
      best_points = std::move(points);
      best_reprojection =
          reprojection_count > 0 ? reprojection_sum / reprojection_count : 0.0;
      best_parallax = median_value(parallax_values);
    }
  }

  if (best_pose == nullptr || best_cheirality < 8) {
    return result;
  }

  result.valid = true;
  result.E = final_E;
  result.R = best_pose->R;
  result.t = best_pose->t;
  result.inlier_indices = std::move(best_valid_indices);
  result.points3d = std::move(best_points);
  result.mean_reprojection_error_px = best_reprojection;
  result.median_parallax_deg = best_parallax;
  return result;
}

}  // namespace scanner
