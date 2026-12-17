#pragma once

#include <Eigen/Core>

#include <cstdint>
#include <vector>

namespace scanner {

struct CameraIntrinsics {
  double fx = 600.0;
  double fy = 600.0;
  double cx = 400.0;
  double cy = 300.0;
  double k1 = 0.0;
  double k2 = 0.0;
  double p1 = 0.0;
  double p2 = 0.0;
  double k3 = 0.0;
};

struct Point2D {
  double x = 0.0;
  double y = 0.0;
};

struct TwoViewResult {
  bool valid = false;
  Eigen::Matrix3d E = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  std::vector<int> inlier_indices;
  std::vector<Eigen::Vector3d> points3d;
  double mean_reprojection_error_px = 0.0;
  double median_parallax_deg = 0.0;
};

Eigen::Vector2d distort_normalized(
    const Eigen::Vector2d& point,
    const CameraIntrinsics& camera);

Eigen::Matrix2d normalized_distortion_jacobian(
    const Eigen::Vector2d& point,
    const CameraIntrinsics& camera);

Eigen::Vector2d pixel_to_normalized(const Point2D& point, const CameraIntrinsics& camera);
Eigen::Vector2d normalized_to_pixel(const Eigen::Vector2d& point, const CameraIntrinsics& camera);

bool estimate_essential_8point(
    const std::vector<Eigen::Vector2d>& points1_normalized,
    const std::vector<Eigen::Vector2d>& points2_normalized,
    Eigen::Matrix3d& E);

bool triangulate_dlt(
    const Eigen::Vector2d& point1_normalized,
    const Eigen::Vector2d& point2_normalized,
    const Eigen::Matrix3d& R,
    const Eigen::Vector3d& t,
    Eigen::Vector3d& point3d);

TwoViewResult estimate_two_view_geometry(
    const std::vector<Point2D>& points1_pixels,
    const std::vector<Point2D>& points2_pixels,
    const CameraIntrinsics& camera,
    double threshold_px = 2.0,
    int max_iterations = 600,
    double confidence = 0.999,
    std::uint32_t seed = 12345);

}  // namespace scanner
