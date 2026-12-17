#include "scanner/stage_sfm.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace scanner {

SfmStageResult run_sfm_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const std::vector<PairMatchResult>& pair_results,
    const GeometryStageResult& geometry_result,
    const std::filesystem::path& output_dir) {
  namespace fs = std::filesystem;
  if (geometry_result.best_image_a < 0 || geometry_result.best_image_b < 0) {
    throw std::runtime_error("SFM: no hay par inicial candidato de geometry");
  }

  SfmOptions options;
  options.initial_image_a = geometry_result.best_image_a;
  options.initial_image_b = geometry_result.best_image_b;
  options.reprojection_threshold_px = config.ransac_threshold_px;
  options.ransac_max_iterations = config.ransac_max_iterations;
  options.ransac_confidence = config.ransac_confidence;
  options.min_parallax_deg = config.sfm_min_parallax_deg;
  options.seed = 10007u + static_cast<std::uint32_t>(
                            geometry_result.best_image_a * 131 + geometry_result.best_image_b * 17);

  const auto start = std::chrono::steady_clock::now();
  SfmStageResult result;
  result.total_images = images.size();
  result.reconstruction = run_incremental_sfm(
      feature_sets,
      pair_results,
      CameraIntrinsics{config.fx, config.fy, config.cx, config.cy,
                       config.k1, config.k2, config.p1, config.p2, config.k3},
      options);
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();

  const SfmResult& reconstruction = result.reconstruction;
  result.valid = reconstruction.valid;
  result.images_registered = reconstruction.registered_order.size();
  result.points3d = reconstruction.points.size();
  result.mean_reprojection_error_px = reconstruction.mean_reprojection_error_px;

  std::vector<int> observations_per_image(images.size(), 0);
  for (const Point3D& point : reconstruction.points) {
    for (const Observation& observation : point.observations) {
      if (observation.image >= 0 && observation.image < static_cast<int>(images.size())) {
        ++observations_per_image[static_cast<std::size_t>(observation.image)];
      }
    }
  }

  const fs::path stats_path = output_dir / "sfm_stats.csv";
  std::ofstream stats(stats_path);
  if (!stats) {
    throw std::runtime_error("no se pudo escribir: " + stats_path.string());
  }
  stats << "image,registered,pnp_inliers,observations,center_x,center_y,center_z\n";
  for (std::size_t i = 0; i < images.size(); ++i) {
    const CameraPose& camera_pose = reconstruction.cameras[i];
    const bool registered = camera_pose.registered;
    const int pnp_inliers = i < reconstruction.registration_inliers.size()
                                ? reconstruction.registration_inliers[i]
                                : 0;
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    if (registered) {
      center = -camera_pose.R.transpose() * camera_pose.t;
    }
    stats << fs::path(images[i]).filename().string() << ',' << (registered ? 1 : 0) << ','
          << pnp_inliers << ',' << observations_per_image[i] << ',' << std::fixed
          << std::setprecision(4) << center.x() << ',' << center.y() << ',' << center.z()
          << '\n';
  }

  const double fraction = images.empty()
                              ? 0.0
                              : static_cast<double>(result.images_registered) / images.size();
  const fs::path summary_path = output_dir / "sfm_summary.json";
  std::ofstream summary(summary_path);
  if (!summary) {
    throw std::runtime_error("no se pudo escribir: " + summary_path.string());
  }
  summary << "{\n";
  summary << "  \"valid\": " << (result.valid ? "true" : "false") << ",\n";
  summary << "  \"initial_pair\": {\n";
  summary << "    \"image_a\": " << std::quoted(fs::path(images[static_cast<std::size_t>(geometry_result.best_image_a)]).filename().string()) << ",\n";
  summary << "    \"image_b\": " << std::quoted(fs::path(images[static_cast<std::size_t>(geometry_result.best_image_b)]).filename().string()) << ",\n";
  summary << "    \"geometry_inliers\": " << geometry_result.best_inliers << ",\n";
  summary << "    \"geometry_reprojection_error_px\": " << geometry_result.best_reprojection_error_px << "\n";
  summary << "  },\n";
  summary << "  \"total_images\": " << result.total_images << ",\n";
  summary << "  \"registered_images\": " << result.images_registered << ",\n";
  summary << "  \"registered_fraction\": " << fraction << ",\n";
  summary << "  \"points3d\": " << result.points3d << ",\n";
  summary << "  \"mean_reprojection_error_px\": " << result.mean_reprojection_error_px << ",\n";
  summary << "  \"options\": {\n";
  summary << "    \"reprojection_threshold_px\": " << options.reprojection_threshold_px << ",\n";
  summary << "    \"ransac_max_iterations\": " << options.ransac_max_iterations << ",\n";
  summary << "    \"ransac_confidence\": " << options.ransac_confidence << ",\n";
  summary << "    \"min_parallax_deg\": " << options.min_parallax_deg << "\n";
  summary << "  }\n";
  summary << "}\n";

  std::cout << "\nSFM incremental:\n";
  std::cout << "  imagenes registradas: " << result.images_registered << '/' << result.total_images
            << '\n';
  std::cout << "  puntos 3D: " << result.points3d << '\n';
  std::cout << "  error medio reproyeccion: " << std::fixed << std::setprecision(3)
            << result.mean_reprojection_error_px << " px\n";
  std::cout << "  tiempo sfm: " << std::fixed << std::setprecision(1) << result.elapsed_ms
            << " ms\n";
  return result;
}

}  // namespace scanner
