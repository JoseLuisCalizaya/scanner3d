#include "scanner/stage_export.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "scanner/geometry.hpp"
#include "scanner/ply_io.hpp"

namespace scanner {
namespace {

double reprojection_error_px(
    const Eigen::Vector3d& point,
    const CameraPose& pose,
    const Keypoint& keypoint,
    const CameraIntrinsics& camera) {
  const Eigen::Vector3d camera_point = pose.R * point + pose.t;
  if (camera_point.z() <= 1.0e-9) {
    return std::numeric_limits<double>::infinity();
  }
  const Eigen::Vector2d normalized(
      camera_point.x() / camera_point.z(),
      camera_point.y() / camera_point.z());
  const Eigen::Vector2d projected = normalized_to_pixel(normalized, camera);
  return (projected - Eigen::Vector2d(keypoint.x, keypoint.y)).norm();
}

}  // namespace

ExportStageResult run_export_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const BundleAdjustmentStageResult& ba_result,
    const std::filesystem::path& output_dir) {
  namespace fs = std::filesystem;
  if (!ba_result.valid) {
    throw std::runtime_error("export: bundle adjustment no es valido");
  }
  const SfmResult& reconstruction = ba_result.reconstruction;
  const CameraIntrinsics camera{config.fx, config.fy, config.cx, config.cy,
                                config.k1, config.k2, config.p1, config.p2,
                                config.k3};

  ExportStageResult result;
  const auto start = std::chrono::steady_clock::now();
  std::vector<ColoredPoint> cloud;
  cloud.reserve(reconstruction.points.size());

  std::vector<cv::Mat> color_images(images.size());
  std::vector<bool> loaded(images.size(), false);

  for (const Point3D& point : reconstruction.points) {
    int best_image = -1;
    int best_feature = -1;
    double best_error = std::numeric_limits<double>::infinity();
    for (const Observation& observation : point.observations) {
      if (observation.image < 0 ||
          observation.image >= static_cast<int>(images.size()) ||
          observation.feature < 0) {
        continue;
      }
      const FeatureSet& feature_set = feature_sets[static_cast<std::size_t>(observation.image)];
      if (static_cast<std::size_t>(observation.feature) >= feature_set.keypoints.size()) {
        continue;
      }
      const CameraPose& pose =
          reconstruction.cameras[static_cast<std::size_t>(observation.image)];
      if (!pose.registered) {
        continue;
      }
      const double error = reprojection_error_px(
          point.position,
          pose,
          feature_set.keypoints[static_cast<std::size_t>(observation.feature)],
          camera);
      if (std::isfinite(error) && error < best_error) {
        best_error = error;
        best_image = observation.image;
        best_feature = observation.feature;
      }
    }

    ColoredPoint colored;
    colored.position = point.position;
    if (best_image >= 0) {
      const std::size_t image_index = static_cast<std::size_t>(best_image);
      if (!loaded[image_index]) {
        color_images[image_index] = cv::imread(images[image_index], cv::IMREAD_COLOR);
        loaded[image_index] = true;
        if (color_images[image_index].empty()) {
          throw std::runtime_error("export: no se pudo leer imagen " + images[image_index]);
        }
      }
      const cv::Mat& image = color_images[image_index];
      const Keypoint& keypoint =
          feature_sets[image_index].keypoints[static_cast<std::size_t>(best_feature)];
      const int x = std::clamp(
          static_cast<int>(std::lround(keypoint.x)), 0, image.cols - 1);
      const int y = std::clamp(
          static_cast<int>(std::lround(keypoint.y)), 0, image.rows - 1);
      const cv::Vec3b bgr = image.at<cv::Vec3b>(y, x);
      colored.color = {
          static_cast<std::uint8_t>(bgr[2]),
          static_cast<std::uint8_t>(bgr[1]),
          static_cast<std::uint8_t>(bgr[0])};
      ++result.points_colored;
    }
    cloud.push_back(colored);
  }

  const fs::path ply_path = output_dir / "cloud.ply";
  write_ply(ply_path.string(), cloud);
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
  result.points_exported = cloud.size();
  result.valid = true;

  const double registered_fraction =
      images.empty()
          ? 0.0
          : static_cast<double>(ba_result.images_registered) / static_cast<double>(images.size());

  const fs::path metrics_path = output_dir / "metrics.json";
  std::ofstream metrics(metrics_path);
  if (!metrics) {
    throw std::runtime_error("no se pudo escribir: " + metrics_path.string());
  }
  metrics << "{\n";
  metrics << "  \"valid\": true,\n";
  metrics << "  \"total_images\": " << images.size() << ",\n";
  metrics << "  \"images_registered\": " << ba_result.images_registered << ",\n";
  metrics << "  \"registered_fraction\": " << std::setprecision(10) << registered_fraction << ",\n";
  metrics << "  \"points3d_ba\": " << reconstruction.points.size() << ",\n";
  metrics << "  \"points_exported\": " << result.points_exported << ",\n";
  metrics << "  \"points_colored\": " << result.points_colored << ",\n";
  metrics << "  \"ply_file\": \"cloud.ply\",\n";
  metrics << "  \"ba\": {\n";
  metrics << "    \"converged\": " << (ba_result.converged ? "true" : "false") << ",\n";
  metrics << "    \"iterations\": " << ba_result.iterations << ",\n";
  metrics << "    \"initial_cost\": " << ba_result.initial_cost << ",\n";
  metrics << "    \"final_cost\": " << ba_result.final_cost << ",\n";
  metrics << "    \"initial_mean_reprojection_error_px\": " << ba_result.initial_mean_reprojection_error_px << ",\n";
  metrics << "    \"final_mean_reprojection_error_px\": " << ba_result.final_mean_reprojection_error_px << ",\n";
  metrics << "    \"final_median_reprojection_error_px\": " << ba_result.final_median_reprojection_error_px << ",\n";
  metrics << "    \"final_max_reprojection_error_px\": " << ba_result.final_max_reprojection_error_px << ",\n";
  metrics << "    \"elapsed_ms\": " << ba_result.elapsed_ms << "\n";
  metrics << "  },\n";
  metrics << "  \"export_elapsed_ms\": " << result.elapsed_ms << ",\n";
  metrics << "  \"config\": {\n";
  metrics << "    \"fx\": " << config.fx << ",\n";
  metrics << "    \"fy\": " << config.fy << ",\n";
  metrics << "    \"cx\": " << config.cx << ",\n";
  metrics << "    \"cy\": " << config.cy << ",\n";
  metrics << "    \"max_features\": " << config.max_features << ",\n";
  metrics << "    \"match_ratio\": " << config.match_ratio << ",\n";
  metrics << "    \"ransac_threshold_px\": " << config.ransac_threshold_px << ",\n";
  metrics << "    \"ransac_max_iterations\": " << config.ransac_max_iterations << ",\n";
  metrics << "    \"sfm_min_parallax_deg\": " << config.sfm_min_parallax_deg << ",\n";
  metrics << "    \"ba_huber_delta_px\": " << config.ba_huber_delta_px << ",\n";
  metrics << "    \"ba_max_iterations\": " << config.ba_max_iterations << "\n";
  metrics << "  }\n";
  metrics << "}\n";

  std::cout << "\nExportacion:\n";
  std::cout << "  puntos exportados: " << result.points_exported << '\n';
  std::cout << "  puntos con color: " << result.points_colored << '\n';
  std::cout << "  cloud: " << ply_path.string() << '\n';
  std::cout << "  metricas: " << metrics_path.string() << '\n';
  std::cout << "  tiempo export: " << std::fixed << std::setprecision(1)
            << result.elapsed_ms << " ms\n";
  return result;
}

}  // namespace scanner
