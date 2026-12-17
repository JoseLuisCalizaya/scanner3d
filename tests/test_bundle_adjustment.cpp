#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "scanner/bundle_adjustment.hpp"

namespace {

int failures = 0;

void check(bool condition, const std::string& name) {
  if (condition) {
    std::cout << "ok: " << name << '\n';
  } else {
    std::cerr << "FAIL: " << name << '\n';
    ++failures;
  }
}

Eigen::Matrix3d skew(const Eigen::Vector3d& vector) {
  Eigen::Matrix3d matrix;
  matrix << 0.0, -vector.z(), vector.y(),
      vector.z(), 0.0, -vector.x(),
      -vector.y(), vector.x(), 0.0;
  return matrix;
}

void test_bundle_adjustment() {
  scanner::CameraIntrinsics camera;
  const int camera_count = 4;
  std::vector<Eigen::Matrix3d> true_rotations;
  std::vector<Eigen::Vector3d> true_translations;
  for (int k = 0; k < camera_count; ++k) {
    const double angle = -0.45 + 0.30 * static_cast<double>(k);
    const Eigen::Matrix3d q =
        Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY()).toRotationMatrix();
    true_rotations.push_back(q.transpose());
    true_translations.emplace_back(0.0, 0.0, 5.0);
  }

  std::vector<Eigen::Vector3d> true_points;
  for (int iz = -1; iz <= 1; ++iz) {
    for (int iy = -1; iy <= 1; ++iy) {
      for (int ix = -1; ix <= 1; ++ix) {
        const Eigen::Vector3d point(
            0.50 * static_cast<double>(ix),
            0.45 * static_cast<double>(iy),
            0.35 * static_cast<double>(iz));
        bool visible = true;
        for (int k = 0; k < camera_count; ++k) {
          const Eigen::Vector3d camera_point =
              true_rotations[static_cast<std::size_t>(k)] * point +
              true_translations[static_cast<std::size_t>(k)];
          if (camera_point.z() <= 0.5) {
            visible = false;
            break;
          }
          const Eigen::Vector2d normalized(
              camera_point.x() / camera_point.z(),
              camera_point.y() / camera_point.z());
          const Eigen::Vector2d pixel = scanner::normalized_to_pixel(normalized, camera);
          if (pixel.x() < 20.0 || pixel.x() > 780.0 || pixel.y() < 20.0 || pixel.y() > 580.0) {
            visible = false;
            break;
          }
        }
        if (visible) {
          true_points.push_back(point);
        }
      }
    }
  }

  std::vector<scanner::FeatureSet> features(static_cast<std::size_t>(camera_count));
  for (int k = 0; k < camera_count; ++k) {
    scanner::FeatureSet& set = features[static_cast<std::size_t>(k)];
    set.width = 800;
    set.height = 600;
    for (const Eigen::Vector3d& point : true_points) {
      const Eigen::Vector3d camera_point =
          true_rotations[static_cast<std::size_t>(k)] * point +
          true_translations[static_cast<std::size_t>(k)];
      const Eigen::Vector2d normalized(
          camera_point.x() / camera_point.z(),
          camera_point.y() / camera_point.z());
      const Eigen::Vector2d pixel = scanner::normalized_to_pixel(normalized, camera);
      scanner::Keypoint keypoint;
      keypoint.x = static_cast<float>(pixel.x());
      keypoint.y = static_cast<float>(pixel.y());
      keypoint.response = 1.0f;
      keypoint.descriptor.fill(0.0f);
      set.keypoints.push_back(keypoint);
    }
  }

  scanner::SfmResult initial;
  initial.valid = true;
  initial.cameras.resize(static_cast<std::size_t>(camera_count));
  initial.registration_inliers.assign(static_cast<std::size_t>(camera_count), 100);
  initial.registration_reprojection_error_px.assign(static_cast<std::size_t>(camera_count), 0.0);
  initial.registered_order = {0, 1, 2, 3};
  for (int k = 0; k < camera_count; ++k) {
    scanner::CameraPose pose;
    pose.registered = true;
    pose.R = true_rotations[static_cast<std::size_t>(k)];
    pose.t = true_translations[static_cast<std::size_t>(k)];
    if (k > 0) {
      const Eigen::Vector3d delta_rotation(0.006, -0.004, 0.005);
      pose.R = (Eigen::Matrix3d::Identity() + skew(delta_rotation)) * pose.R;
      pose.t += Eigen::Vector3d(0.015, -0.012, 0.018);
    }
    initial.cameras[static_cast<std::size_t>(k)] = pose;
  }

  for (std::size_t index = 0; index < true_points.size(); ++index) {
    scanner::Point3D point;
    point.position = true_points[index] +
                     Eigen::Vector3d(0.02 * std::sin(static_cast<double>(index)),
                                     -0.015 * std::cos(static_cast<double>(index)),
                                     0.018 * std::sin(static_cast<double>(index) + 1.0));
    for (int k = 0; k < camera_count; ++k) {
      point.observations.push_back({k, static_cast<int>(index)});
    }
    initial.points.push_back(point);
  }

  scanner::BundleAdjustmentOptions options;
  options.huber_delta_px = 2.0;
  options.max_iterations = 30;
  options.lambda_initial = 1.0e-3;
  options.lambda_factor = 10.0;
  options.tolerance = 1.0e-10;
  options.fixed_image = 0;

  const scanner::BundleAdjustmentResult result =
      scanner::run_bundle_adjustment(initial, features, camera, options);
  std::cout << "ba points=" << true_points.size() << " valid=" << result.valid
            << " converged=" << result.converged << " iterations=" << result.iterations
            << " mean=" << result.initial_mean_reprojection_error_px << " -> "
            << result.final_mean_reprojection_error_px
            << " max=" << result.final_max_reprojection_error_px << '\n';
  check(result.valid, "BA valido");
  check(result.iterations > 0, "BA realiza iteraciones");
  check(result.final_mean_reprojection_error_px <
            result.initial_mean_reprojection_error_px,
        "BA reduce el error medio");
  check(result.final_mean_reprojection_error_px < 0.01, "BA logra error medio bajo");
  check(result.final_max_reprojection_error_px < 0.05, "BA logra error maximo bajo");
  check((result.reconstruction.cameras[0].R - initial.cameras[0].R).norm() < 1.0e-12,
        "BA mantiene fija la camara fijada");
  check((result.reconstruction.cameras[0].t - initial.cameras[0].t).norm() < 1.0e-12,
        "BA mantiene fija la traslacion de la camara fijada");
}

}  // namespace

int main() {
  try {
    test_bundle_adjustment();
  } catch (const std::exception& error) {
    std::cerr << "Excepcion no esperada: " << error.what() << '\n';
    return 1;
  }
  if (failures != 0) {
    std::cerr << failures << " pruebas fallaron\n";
    return 1;
  }
  std::cout << "Todas las pruebas de bundle adjustment pasaron\n";
  return 0;
}
