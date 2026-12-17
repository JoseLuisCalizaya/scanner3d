#pragma once

#include <Eigen/Core>

#include <cstdint>
#include <vector>

#include "scanner/features.hpp"
#include "scanner/geometry.hpp"
#include "scanner/matching.hpp"

namespace scanner {

struct SfmOptions {
  int initial_image_a = -1;
  int initial_image_b = -1;
  double reprojection_threshold_px = 2.0;
  int ransac_max_iterations = 600;
  double ransac_confidence = 0.999;
  double min_parallax_deg = 1.0;
  int min_pnp_correspondences = 8;
  int min_pnp_inliers = 8;
  std::uint32_t seed = 12345u;
};

struct CameraPose {
  bool registered = false;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
};

struct Observation {
  int image = -1;
  int feature = -1;
};

struct Point3D {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  std::vector<Observation> observations;
};

struct PnPResult {
  bool valid = false;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  std::vector<int> inlier_indices;
  double mean_reprojection_error_px = 0.0;
};

struct SfmResult {
  bool valid = false;
  std::vector<CameraPose> cameras;
  std::vector<Point3D> points;
  std::vector<int> registered_order;
  std::vector<int> registration_inliers;
  std::vector<double> registration_reprojection_error_px;
  double mean_reprojection_error_px = 0.0;
};

PnPResult estimate_pose_pnp_ransac(
    const std::vector<Point2D>& points2d_pixels,
    const std::vector<Eigen::Vector3d>& points3d_world,
    const CameraIntrinsics& camera,
    double threshold_px = 2.0,
    int max_iterations = 600,
    double confidence = 0.999,
    std::uint32_t seed = 12345u);

SfmResult run_incremental_sfm(
    const std::vector<FeatureSet>& features,
    const std::vector<PairMatchResult>& pairs,
    const CameraIntrinsics& camera,
    const SfmOptions& options);

}  // namespace scanner
