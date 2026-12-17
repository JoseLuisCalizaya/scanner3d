#include "scanner/stage_bundle_adjustment.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace scanner {

BundleAdjustmentStageResult run_bundle_adjustment_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const SfmResult& sfm_result,
    const std::filesystem::path& output_dir) {
  namespace fs = std::filesystem;
  if (!sfm_result.valid) {
    throw std::runtime_error("BA: la reconstruccion SFM no es valida");
  }

  BundleAdjustmentOptions options;
  options.huber_delta_px = config.ba_huber_delta_px;
  options.max_iterations = config.ba_max_iterations;

  const CameraIntrinsics camera{config.fx, config.fy, config.cx, config.cy,
                                config.k1, config.k2, config.p1, config.p2,
                                config.k3};
  const auto start = std::chrono::steady_clock::now();
  const BundleAdjustmentResult ba =
      run_bundle_adjustment(sfm_result, feature_sets, camera, options);
  const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();

  BundleAdjustmentStageResult result;
  result.valid = ba.valid;
  result.converged = ba.converged;
  result.iterations = ba.iterations;
  result.images_registered = ba.reconstruction.registered_order.size();
  result.points3d = ba.reconstruction.points.size();
  result.initial_cost = ba.initial_cost;
  result.final_cost = ba.final_cost;
  result.initial_mean_reprojection_error_px = ba.initial_mean_reprojection_error_px;
  result.final_mean_reprojection_error_px = ba.final_mean_reprojection_error_px;
  result.final_median_reprojection_error_px = ba.final_median_reprojection_error_px;
  result.final_max_reprojection_error_px = ba.final_max_reprojection_error_px;
  result.elapsed_ms = elapsed_ms;
  result.reconstruction = ba.reconstruction;

  const fs::path history_path = output_dir / "ba_history.csv";
  std::ofstream history(history_path);
  if (!history) {
    throw std::runtime_error("no se pudo escribir: " + history_path.string());
  }
  history << "iteration,cost,mean_reprojection_error_px\n";
  for (std::size_t i = 0; i < ba.cost_history.size(); ++i) {
    const double mean_error =
        i < ba.mean_error_history.size() ? ba.mean_error_history[i] : 0.0;
    history << i << ',' << std::setprecision(10) << ba.cost_history[i] << ','
            << mean_error << '\n';
  }

  std::vector<int> observations_per_image(images.size(), 0);
  for (const Point3D& point : ba.reconstruction.points) {
    for (const Observation& observation : point.observations) {
      if (observation.image >= 0 && observation.image < static_cast<int>(images.size())) {
        ++observations_per_image[static_cast<std::size_t>(observation.image)];
      }
    }
  }

  const fs::path cameras_path = output_dir / "ba_cameras.csv";
  std::ofstream cameras(cameras_path);
  if (!cameras) {
    throw std::runtime_error("no se pudo escribir: " + cameras_path.string());
  }
  cameras << "image,registered,center_x,center_y,center_z,observations\n";
  for (std::size_t i = 0; i < images.size(); ++i) {
    const CameraPose& camera_pose = ba.reconstruction.cameras[i];
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    if (camera_pose.registered) {
      center = -camera_pose.R.transpose() * camera_pose.t;
    }
    cameras << fs::path(images[i]).filename().string() << ','
            << (camera_pose.registered ? 1 : 0) << ',' << std::fixed
            << std::setprecision(4) << center.x() << ',' << center.y() << ',' << center.z()
            << ',' << observations_per_image[i] << '\n';
  }

  const fs::path poses_path = output_dir / "ba_poses.csv";
  std::ofstream poses(poses_path);
  if (!poses) {
    throw std::runtime_error("no se pudo escribir: " + poses_path.string());
  }
  poses << "image,registered,r00,r01,r02,r10,r11,r12,r20,r21,r22,tx,ty,tz\n";
  poses << std::setprecision(9);
  for (std::size_t i = 0; i < images.size(); ++i) {
    const CameraPose& camera_pose = ba.reconstruction.cameras[i];
    poses << fs::path(images[i]).filename().string() << ','
          << (camera_pose.registered ? 1 : 0);
    if (camera_pose.registered) {
      for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
          poses << ',' << camera_pose.R(row, column);
        }
      }
      poses << ',' << camera_pose.t.x() << ',' << camera_pose.t.y() << ','
            << camera_pose.t.z();
    } else {
      for (int k = 0; k < 12; ++k) {
        poses << ",0";
      }
    }
    poses << '\n';
  }

  const fs::path observations_path = output_dir / "ba_observations.csv";
  std::ofstream observations_file(observations_path);
  if (!observations_file) {
    throw std::runtime_error("no se pudo escribir: " + observations_path.string());
  }
  observations_file << "point_id,image,feature,u,v\n";
  observations_file << std::fixed << std::setprecision(6);
  for (std::size_t point_index = 0; point_index < ba.reconstruction.points.size(); ++point_index) {
    for (const Observation& observation :
         ba.reconstruction.points[point_index].observations) {
      if (observation.image < 0 || observation.image >= static_cast<int>(images.size()) ||
          observation.feature < 0 ||
          static_cast<std::size_t>(observation.feature) >=
              feature_sets[static_cast<std::size_t>(observation.image)].keypoints.size()) {
        continue;
      }
      const Keypoint& keypoint =
          feature_sets[static_cast<std::size_t>(observation.image)]
              .keypoints[static_cast<std::size_t>(observation.feature)];
      observations_file << point_index << ','
                        << fs::path(images[static_cast<std::size_t>(observation.image)])
                               .filename()
                               .string()
                        << ',' << observation.feature << ',' << keypoint.x << ','
                        << keypoint.y << '\n';
    }
  }

  const int fixed_image = options.fixed_image >= 0
                              ? options.fixed_image
                              : (sfm_result.registered_order.empty()
                                     ? -1
                                     : sfm_result.registered_order.front());
  const std::string fixed_name =
      (fixed_image >= 0 && fixed_image < static_cast<int>(images.size()))
          ? fs::path(images[static_cast<std::size_t>(fixed_image)]).filename().string()
          : std::string();

  const fs::path summary_path = output_dir / "ba_summary.json";
  std::ofstream summary(summary_path);
  if (!summary) {
    throw std::runtime_error("no se pudo escribir: " + summary_path.string());
  }
  summary << "{\n";
  summary << "  \"valid\": " << (result.valid ? "true" : "false") << ",\n";
  summary << "  \"converged\": " << (result.converged ? "true" : "false") << ",\n";
  summary << "  \"iterations\": " << result.iterations << ",\n";
  summary << "  \"images_registered\": " << result.images_registered << ",\n";
  summary << "  \"points3d\": " << result.points3d << ",\n";
  summary << "  \"initial_cost\": " << std::setprecision(10) << result.initial_cost << ",\n";
  summary << "  \"final_cost\": " << result.final_cost << ",\n";
  summary << "  \"initial_mean_reprojection_error_px\": " << result.initial_mean_reprojection_error_px << ",\n";
  summary << "  \"final_mean_reprojection_error_px\": " << result.final_mean_reprojection_error_px << ",\n";
  summary << "  \"final_median_reprojection_error_px\": " << result.final_median_reprojection_error_px << ",\n";
  summary << "  \"final_max_reprojection_error_px\": " << result.final_max_reprojection_error_px << ",\n";
  summary << "  \"options\": {\n";
  summary << "    \"huber_delta_px\": " << options.huber_delta_px << ",\n";
  summary << "    \"max_iterations\": " << options.max_iterations << ",\n";
  summary << "    \"lambda_initial\": " << options.lambda_initial << ",\n";
  summary << "    \"lambda_factor\": " << options.lambda_factor << ",\n";
  summary << "    \"tolerance\": " << options.tolerance << ",\n";
  summary << "    \"fixed_image\": " << std::quoted(fixed_name) << "\n";
  summary << "  }\n";
  summary << "}\n";

  std::cout << "\nBundle adjustment:\n";
  std::cout << "  valido: " << (result.valid ? "si" : "no")
            << " | convergido: " << (result.converged ? "si" : "no") << '\n';
  std::cout << "  iteraciones: " << result.iterations << '\n';
  std::cout << "  imagenes: " << result.images_registered << " | puntos 3D: " << result.points3d
            << '\n';
  std::cout << "  error medio reproyeccion: " << std::fixed << std::setprecision(3)
            << result.initial_mean_reprojection_error_px << " -> "
            << result.final_mean_reprojection_error_px << " px\n";
  std::cout << "  costo: " << result.initial_cost << " -> " << result.final_cost << '\n';
  std::cout << "  tiempo ba: " << std::fixed << std::setprecision(1) << result.elapsed_ms
            << " ms\n";
  return result;
}

}  // namespace scanner
