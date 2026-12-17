#include "scanner/bundle_adjustment.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

namespace scanner {
namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();

struct ObservationData {
  int point_index = -1;
  int image = -1;
  Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
};

struct Evaluation {
  bool valid = false;
  double cost = kInfinity;
  double mean_error = kInfinity;
  std::vector<double> errors;
};

Eigen::Matrix3d skew_symmetric(const Eigen::Vector3d& vector) {
  Eigen::Matrix3d matrix;
  matrix << 0.0, -vector.z(), vector.y(),
      vector.z(), 0.0, -vector.x(),
      -vector.y(), vector.x(), 0.0;
  return matrix;
}

Eigen::Matrix3d exp_so3(const Eigen::Vector3d& omega) {
  const double theta = omega.norm();
  const Eigen::Matrix3d K = skew_symmetric(omega);
  if (theta < 1.0e-12) {
    return Eigen::Matrix3d::Identity() + K + 0.5 * K * K;
  }
  const double a = std::sin(theta) / theta;
  const double b = (1.0 - std::cos(theta)) / (theta * theta);
  return Eigen::Matrix3d::Identity() + a * K + b * K * K;
}

bool project_residual(
    const Eigen::Vector3d& point,
    const CameraPose& pose,
    const Eigen::Vector2d& observed_pixel,
    const CameraIntrinsics& camera,
    Eigen::Vector2d& residual) {
  const Eigen::Vector3d camera_point = pose.R * point + pose.t;
  if (camera_point.z() <= 1.0e-9) {
    return false;
  }
  const Eigen::Vector2d normalized(
      camera_point.x() / camera_point.z(),
      camera_point.y() / camera_point.z());
  const Eigen::Vector2d projected = normalized_to_pixel(normalized, camera);
  residual = projected - observed_pixel;
  return residual.allFinite();
}

Evaluation evaluate_state(
    const std::vector<CameraPose>& cameras,
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<ObservationData>& observations,
    const CameraIntrinsics& camera,
    double huber_delta) {
  Evaluation result;
  result.cost = 0.0;
  result.errors.reserve(observations.size());
  double error_sum = 0.0;
  for (const ObservationData& observation : observations) {
    Eigen::Vector2d residual;
    if (observation.point_index < 0 ||
        static_cast<std::size_t>(observation.point_index) >= points.size() ||
        observation.image < 0 ||
        static_cast<std::size_t>(observation.image) >= cameras.size() ||
        !project_residual(
            points[static_cast<std::size_t>(observation.point_index)],
            cameras[static_cast<std::size_t>(observation.image)],
            observation.pixel,
            camera,
            residual)) {
      result.valid = false;
      return result;
    }
    const double norm = residual.norm();
    result.errors.push_back(norm);
    error_sum += norm;
    if (norm <= huber_delta) {
      result.cost += 0.5 * norm * norm;
    } else {
      result.cost += huber_delta * (norm - 0.5 * huber_delta);
    }
  }
  if (observations.empty()) {
    result.valid = false;
    return result;
  }
  result.valid = true;
  result.mean_error = error_sum / static_cast<double>(observations.size());
  return result;
}

}  // namespace

BundleAdjustmentResult run_bundle_adjustment(
    const SfmResult& input,
    const std::vector<FeatureSet>& features,
    const CameraIntrinsics& camera,
    const BundleAdjustmentOptions& options) {
  BundleAdjustmentResult result;
  result.reconstruction = input;
  if (!input.valid || input.cameras.empty() || input.points.empty() ||
      options.huber_delta_px <= 0.0 || options.max_iterations < 1 ||
      options.lambda_initial <= 0.0 || options.lambda_factor <= 1.0 ||
      options.tolerance < 0.0) {
    return result;
  }

  const int image_count = static_cast<int>(input.cameras.size());
  const int point_count = static_cast<int>(input.points.size());
  int fixed_image = options.fixed_image;
  if (fixed_image < 0 && !input.registered_order.empty()) {
    fixed_image = input.registered_order.front();
  }
  if (fixed_image < 0 || fixed_image >= image_count ||
      !input.cameras[static_cast<std::size_t>(fixed_image)].registered) {
    return result;
  }

  std::vector<int> camera_parameter_index(static_cast<std::size_t>(image_count), -1);
  std::vector<int> free_cameras;
  for (int image = 0; image < image_count; ++image) {
    if (input.cameras[static_cast<std::size_t>(image)].registered && image != fixed_image) {
      camera_parameter_index[static_cast<std::size_t>(image)] =
          static_cast<int>(free_cameras.size());
      free_cameras.push_back(image);
    }
  }
  const int free_camera_count = static_cast<int>(free_cameras.size());
  if (free_camera_count < 1) {
    return result;
  }

  std::vector<ObservationData> observations;
  for (int point_index = 0; point_index < point_count; ++point_index) {
    for (const Observation& observation :
         input.points[static_cast<std::size_t>(point_index)].observations) {
      if (observation.image < 0 || observation.image >= image_count ||
          !input.cameras[static_cast<std::size_t>(observation.image)].registered ||
          observation.feature < 0) {
        continue;
      }
      const FeatureSet& feature_set = features[static_cast<std::size_t>(observation.image)];
      if (static_cast<std::size_t>(observation.feature) >= feature_set.keypoints.size()) {
        continue;
      }
      const Keypoint& keypoint =
          feature_set.keypoints[static_cast<std::size_t>(observation.feature)];
      if (!std::isfinite(keypoint.x) || !std::isfinite(keypoint.y)) {
        continue;
      }
      ObservationData data;
      data.point_index = point_index;
      data.image = observation.image;
      data.pixel = Eigen::Vector2d(keypoint.x, keypoint.y);
      observations.push_back(data);
    }
  }
  if (observations.empty()) {
    return result;
  }

  std::vector<CameraPose> cameras = input.cameras;
  std::vector<Eigen::Vector3d> points(static_cast<std::size_t>(point_count));
  for (int point_index = 0; point_index < point_count; ++point_index) {
    points[static_cast<std::size_t>(point_index)] =
        input.points[static_cast<std::size_t>(point_index)].position;
  }

  const Evaluation initial_evaluation = evaluate_state(
      cameras, points, observations, camera, options.huber_delta_px);
  if (!initial_evaluation.valid) {
    return result;
  }

  result.initial_cost = initial_evaluation.cost;
  result.initial_mean_reprojection_error_px = initial_evaluation.mean_error;
  result.cost_history.push_back(initial_evaluation.cost);
  result.mean_error_history.push_back(initial_evaluation.mean_error);

  double current_cost = initial_evaluation.cost;
  double lambda = options.lambda_initial;
  bool converged = false;

  for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
    Eigen::MatrixXd Hcc = Eigen::MatrixXd::Zero(6 * free_camera_count, 6 * free_camera_count);
    Eigen::VectorXd gc = Eigen::VectorXd::Zero(6 * free_camera_count);
    std::vector<Eigen::Matrix3d> Hpp(
        static_cast<std::size_t>(point_count), Eigen::Matrix3d::Zero());
    Eigen::VectorXd gp = Eigen::VectorXd::Zero(3 * point_count);
    std::vector<std::map<int, Eigen::Matrix<double, 6, 3>>> cross(
        static_cast<std::size_t>(point_count));

    for (const ObservationData& observation : observations) {
      const CameraPose& pose = cameras[static_cast<std::size_t>(observation.image)];
      const Eigen::Vector3d& point = points[static_cast<std::size_t>(observation.point_index)];
      const Eigen::Vector3d rotated = pose.R * point;
      const Eigen::Vector3d camera_point = rotated + pose.t;
      if (camera_point.z() <= 1.0e-9) {
        continue;
      }
      const double inv_z = 1.0 / camera_point.z();
      const Eigen::Vector2d normalized(camera_point.x() * inv_z, camera_point.y() * inv_z);
      const Eigen::Vector2d distorted = distort_normalized(normalized, camera);
      const Eigen::Vector2d projected(camera.fx * distorted.x() + camera.cx,
                                      camera.fy * distorted.y() + camera.cy);
      const Eigen::Vector2d residual = projected - observation.pixel;
      const double norm = residual.norm();
      const double weight =
          norm <= options.huber_delta_px ? 1.0 : options.huber_delta_px / std::max(norm, 1.0e-12);

      Eigen::Matrix2d pixel_jacobian = normalized_distortion_jacobian(normalized, camera);
      pixel_jacobian.row(0) *= camera.fx;
      pixel_jacobian.row(1) *= camera.fy;
      Eigen::Matrix<double, 2, 3> normalized_jacobian;
      normalized_jacobian << inv_z, 0.0, -camera_point.x() * inv_z * inv_z,
          0.0, inv_z, -camera_point.y() * inv_z * inv_z;
      const Eigen::Matrix<double, 2, 3> projection_jacobian =
          pixel_jacobian * normalized_jacobian;

      const Eigen::Matrix<double, 2, 3> Jp = projection_jacobian * pose.R;
      const std::size_t point_index = static_cast<std::size_t>(observation.point_index);
      Hpp[point_index] += Jp.transpose() * weight * Jp;
      gp.segment<3>(3 * observation.point_index) += Jp.transpose() * weight * residual;

      const int camera_parameter =
          camera_parameter_index[static_cast<std::size_t>(observation.image)];
      if (camera_parameter >= 0) {
        Eigen::Matrix<double, 2, 3> Jrot = projection_jacobian * (-skew_symmetric(rotated));
        Eigen::Matrix<double, 2, 6> Jc;
        Jc.block<2, 3>(0, 0) = Jrot;
        Jc.block<2, 3>(0, 3) = projection_jacobian;
        const int camera_offset = 6 * camera_parameter;
        Hcc.block<6, 6>(camera_offset, camera_offset) += Jc.transpose() * weight * Jc;
        gc.segment<6>(camera_offset) += Jc.transpose() * weight * residual;
        const Eigen::Matrix<double, 6, 3> block = Jc.transpose() * weight * Jp;
        auto it = cross[point_index].find(camera_parameter);
        if (it == cross[point_index].end()) {
          cross[point_index].emplace(camera_parameter, block);
        } else {
          it->second += block;
        }
      }
    }

    bool accepted = false;
    for (int attempt = 0; attempt < 8; ++attempt) {
      Eigen::MatrixXd S = Hcc;
      Eigen::VectorXd rhs = -gc;
      for (int i = 0; i < 6 * free_camera_count; ++i) {
        S(i, i) += lambda * std::max(Hcc(i, i), 1.0e-6);
      }

      std::vector<Eigen::Matrix3d> Hpp_damped(static_cast<std::size_t>(point_count));
      std::vector<Eigen::Matrix3d> Hpp_inverse(static_cast<std::size_t>(point_count));
      std::vector<Eigen::Vector3d> Hpp_inv_gp(static_cast<std::size_t>(point_count));
      bool system_ok = true;
      for (int point_index = 0; point_index < point_count; ++point_index) {
        const std::size_t index = static_cast<std::size_t>(point_index);
        Eigen::Matrix3d H = Hpp[index];
        for (int k = 0; k < 3; ++k) {
          H(k, k) += lambda * std::max(H(k, k), 1.0e-6);
        }
        Hpp_damped[index] = H;
        Hpp_inverse[index] = H.inverse();
        if (!Hpp_inverse[index].allFinite()) {
          system_ok = false;
          break;
        }
        Hpp_inv_gp[index] = Hpp_inverse[index] * gp.segment<3>(3 * point_index);
      }
      if (!system_ok) {
        lambda *= options.lambda_factor;
        continue;
      }

      for (int point_index = 0; point_index < point_count; ++point_index) {
        const std::size_t point_slot = static_cast<std::size_t>(point_index);
        for (const auto& camera_block : cross[point_slot]) {
          const int ci = camera_block.first;
          const Eigen::Matrix<double, 6, 3>& B = camera_block.second;
          rhs.segment<6>(6 * ci) += B * Hpp_inv_gp[point_slot];
          for (const auto& other_block : cross[point_slot]) {
            const int cj = other_block.first;
            const Eigen::Matrix<double, 6, 3>& C = other_block.second;
            S.block<6, 6>(6 * ci, 6 * cj) -= B * Hpp_inverse[point_slot] * C.transpose();
          }
        }
      }

      Eigen::VectorXd delta_camera = Eigen::VectorXd::Zero(6 * free_camera_count);
      if (free_camera_count > 0) {
        const Eigen::LDLT<Eigen::MatrixXd> solver(S);
        delta_camera = solver.solve(rhs);
        if (solver.info() != Eigen::Success || !delta_camera.allFinite()) {
          lambda *= options.lambda_factor;
          continue;
        }
      }

      std::vector<Eigen::Vector3d> delta_points(static_cast<std::size_t>(point_count));
      bool deltas_ok = true;
      for (int point_index = 0; point_index < point_count; ++point_index) {
        const std::size_t index = static_cast<std::size_t>(point_index);
        Eigen::Vector3d rhs_point = gp.segment<3>(3 * point_index);
        for (const auto& camera_block : cross[index]) {
          rhs_point += camera_block.second.transpose() *
                       delta_camera.segment<6>(6 * camera_block.first);
        }
        delta_points[index] = -Hpp_inverse[index] * rhs_point;
        if (!delta_points[index].allFinite()) {
          deltas_ok = false;
          break;
        }
      }
      if (!deltas_ok) {
        lambda *= options.lambda_factor;
        continue;
      }

      std::vector<CameraPose> candidate_cameras = cameras;
      std::vector<Eigen::Vector3d> candidate_points = points;
      for (int ci = 0; ci < free_camera_count; ++ci) {
        const int image = free_cameras[static_cast<std::size_t>(ci)];
        const Eigen::Vector3d delta_rotation = delta_camera.segment<3>(6 * ci);
        const Eigen::Vector3d delta_translation = delta_camera.segment<3>(6 * ci + 3);
        CameraPose& pose = candidate_cameras[static_cast<std::size_t>(image)];
        pose.R = exp_so3(delta_rotation) * cameras[static_cast<std::size_t>(image)].R;
        pose.t = cameras[static_cast<std::size_t>(image)].t + delta_translation;
      }
      for (int point_index = 0; point_index < point_count; ++point_index) {
        candidate_points[static_cast<std::size_t>(point_index)] +=
            delta_points[static_cast<std::size_t>(point_index)];
      }

      const Evaluation candidate_evaluation = evaluate_state(
          candidate_cameras, candidate_points, observations, camera, options.huber_delta_px);
      if (candidate_evaluation.valid && candidate_evaluation.cost < current_cost) {
        const double previous_cost = current_cost;
        cameras = std::move(candidate_cameras);
        points = std::move(candidate_points);
        current_cost = candidate_evaluation.cost;
        result.cost_history.push_back(current_cost);
        result.mean_error_history.push_back(candidate_evaluation.mean_error);
        ++result.iterations;
        lambda = std::max(lambda / options.lambda_factor, 1.0e-9);
        const double relative_reduction =
            (previous_cost - current_cost) / std::max(1.0, std::abs(previous_cost));
        if (relative_reduction < options.tolerance) {
          converged = true;
        }
        accepted = true;
        break;
      }
      lambda *= options.lambda_factor;
      if (lambda > 1.0e12) {
        break;
      }
    }

    if (!accepted || converged) {
      break;
    }
  }

  const Evaluation final_evaluation = evaluate_state(
      cameras, points, observations, camera, options.huber_delta_px);
  if (!final_evaluation.valid) {
    return result;
  }
  std::vector<double> sorted_errors = final_evaluation.errors;
  std::sort(sorted_errors.begin(), sorted_errors.end());
  const std::size_t middle = sorted_errors.size() / 2;

  result.valid = true;
  result.converged = converged;
  result.final_cost = final_evaluation.cost;
  result.final_mean_reprojection_error_px = final_evaluation.mean_error;
  result.final_median_reprojection_error_px =
      sorted_errors.empty()
          ? 0.0
          : (sorted_errors.size() % 2 == 1
                 ? sorted_errors[middle]
                 : 0.5 * (sorted_errors[middle - 1] + sorted_errors[middle]));
  result.final_max_reprojection_error_px = sorted_errors.empty() ? 0.0 : sorted_errors.back();

  result.reconstruction.cameras = std::move(cameras);
  for (int point_index = 0; point_index < point_count; ++point_index) {
    result.reconstruction.points[static_cast<std::size_t>(point_index)].position =
        points[static_cast<std::size_t>(point_index)];
  }
  result.reconstruction.mean_reprojection_error_px = result.final_mean_reprojection_error_px;
  return result;
}

}  // namespace scanner
