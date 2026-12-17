#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "scanner/sfm.hpp"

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

void test_pnp() {
  scanner::CameraIntrinsics camera;
  const Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(0.18, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d translation(0.35, 0.08, 0.6);

  std::vector<scanner::Point2D> points2d;
  std::vector<Eigen::Vector3d> points3d;
  for (int iy = -2; iy <= 2; ++iy) {
    for (int ix = -2; ix <= 2; ++ix) {
      const Eigen::Vector3d point(
          0.45 * static_cast<double>(ix),
          0.45 * static_cast<double>(iy),
          4.2 + 0.12 * static_cast<double>(ix * ix) +
              0.09 * static_cast<double>(iy * iy));
      const Eigen::Vector3d camera_point = rotation * point + translation;
      if (camera_point.z() <= 0.1) {
        continue;
      }
      const Eigen::Vector2d normalized(
          camera_point.x() / camera_point.z(),
          camera_point.y() / camera_point.z());
      const Eigen::Vector2d pixel = scanner::normalized_to_pixel(normalized, camera);
      points2d.push_back({pixel.x(), pixel.y()});
      points3d.push_back(point);
    }
  }

  const scanner::PnPResult result = scanner::estimate_pose_pnp_ransac(
      points2d, points3d, camera, 2.0, 600, 0.999, 7u);
  std::cout << "pnp n=" << points2d.size() << " valid=" << result.valid
            << " inliers=" << result.inlier_indices.size()
            << " err=" << result.mean_reprojection_error_px
            << " Rdiff=" << (result.R - rotation).norm()
            << " t=" << result.t.transpose() << "\n";
  check(result.valid, "PnP valido");
  check(result.inlier_indices.size() == points2d.size(), "PnP usa todos los inliers");
  check((result.R - rotation).norm() < 1.0e-4, "PnP recupera rotacion");
  check((result.t - translation).norm() < 1.0e-3, "PnP recupera traslacion");
  check(result.mean_reprojection_error_px < 0.01, "PnP reproyeccion baja");
}

void test_incremental_sfm() {
  scanner::CameraIntrinsics camera;
  const int camera_count = 5;
  std::vector<Eigen::Matrix3d> rotations;
  std::vector<Eigen::Vector3d> translations;
  for (int k = 0; k < camera_count; ++k) {
    const double angle = -0.7 + 0.35 * static_cast<double>(k);
    const Eigen::Matrix3d q =
        Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY()).toRotationMatrix();
    rotations.push_back(q.transpose());
    translations.emplace_back(0.0, 0.0, 5.0);
  }

  std::vector<Eigen::Vector3d> points3d;
  for (int iz = -1; iz <= 1; ++iz) {
    for (int iy = -2; iy <= 2; ++iy) {
      for (int ix = -2; ix <= 2; ++ix) {
        const Eigen::Vector3d point(
            0.42 * static_cast<double>(ix),
            0.38 * static_cast<double>(iy),
            0.30 * static_cast<double>(iz));
        bool visible = true;
        for (int k = 0; k < camera_count; ++k) {
          const Eigen::Vector3d camera_point = rotations[static_cast<std::size_t>(k)] * point +
                                               translations[static_cast<std::size_t>(k)];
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
          points3d.push_back(point);
        }
      }
    }
  }

  std::vector<scanner::FeatureSet> feature_sets(static_cast<std::size_t>(camera_count));
  for (int k = 0; k < camera_count; ++k) {
    scanner::FeatureSet& set = feature_sets[static_cast<std::size_t>(k)];
    set.width = 800;
    set.height = 600;
    for (const Eigen::Vector3d& point : points3d) {
      const Eigen::Vector3d camera_point = rotations[static_cast<std::size_t>(k)] * point +
                                           translations[static_cast<std::size_t>(k)];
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

  std::vector<scanner::PairMatchResult> pairs;
  for (int a = 0; a < camera_count; ++a) {
    for (int b = a + 1; b < camera_count; ++b) {
      scanner::PairMatchResult pair;
      pair.image_a = a;
      pair.image_b = b;
      pair.gap = b - a;
      for (int index = 0; index < static_cast<int>(points3d.size()); ++index) {
        scanner::Match match;
        match.query_index = index;
        match.train_index = index;
        match.distance = 0.0f;
        pair.matches.push_back(match);
      }
      pairs.push_back(std::move(pair));
    }
  }

  scanner::SfmOptions options;
  options.initial_image_a = 0;
  options.initial_image_b = 2;
  options.reprojection_threshold_px = 2.0;
  options.ransac_max_iterations = 800;
  options.ransac_confidence = 0.999;
  options.min_parallax_deg = 1.0;

  const scanner::SfmResult result =
      scanner::run_incremental_sfm(feature_sets, pairs, camera, options);
  std::cout << "sfm points3d=" << points3d.size() << " registered="
            << result.registered_order.size() << "/" << camera_count
            << " points=" << result.points.size()
            << " err=" << result.mean_reprojection_error_px << "\n";
  check(result.valid, "SFM incremental valido");
  check(result.registered_order.size() == static_cast<std::size_t>(camera_count),
        "SFM registra todas las camaras");
  check(result.points.size() >= points3d.size() / 2, "SFM reconstruye suficientes puntos");
  check(result.mean_reprojection_error_px < 0.05, "SFM tiene reproyeccion baja");
}

}  // namespace

int main() {
  try {
    test_pnp();
    test_incremental_sfm();
  } catch (const std::exception& error) {
    std::cerr << "Excepcion no esperada: " << error.what() << '\n';
    return 1;
  }
  if (failures != 0) {
    std::cerr << failures << " pruebas fallaron\n";
    return 1;
  }
  std::cout << "Todas las pruebas de SFM pasaron\n";
  return 0;
}
