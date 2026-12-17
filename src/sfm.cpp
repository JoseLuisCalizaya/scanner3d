#include "scanner/sfm.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

namespace scanner {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kInfinity = std::numeric_limits<double>::infinity();

double reprojection_error_px(
    const Eigen::Vector3d& world_point,
    const CameraPose& pose,
    const Point2D& pixel,
    const CameraIntrinsics& camera) {
  const Eigen::Vector3d camera_point = pose.R * world_point + pose.t;
  if (camera_point.z() <= 1.0e-9) {
    return kInfinity;
  }
  const Eigen::Vector2d normalized(
      camera_point.x() / camera_point.z(),
      camera_point.y() / camera_point.z());
  const Eigen::Vector2d projected = normalized_to_pixel(normalized, camera);
  return (projected - Eigen::Vector2d(pixel.x, pixel.y)).norm();
}

double reprojection_error_px(
    const Eigen::Vector3d& world_point,
    const CameraPose& pose,
    const Keypoint& keypoint,
    const CameraIntrinsics& camera) {
  return reprojection_error_px(
      world_point, pose, Point2D{keypoint.x, keypoint.y}, camera);
}

bool solve_pnp_dlt(
    const std::vector<Eigen::Vector2d>& normalized_points,
    const std::vector<Eigen::Vector3d>& world_points,
    const std::vector<int>& indices,
    CameraPose& pose) {
  if (indices.size() < 6) {
    return false;
  }
  const Eigen::Index count = static_cast<Eigen::Index>(indices.size());
  Eigen::MatrixXd design(2 * count, 12);
  for (Eigen::Index k = 0; k < count; ++k) {
    const int index = indices[static_cast<std::size_t>(k)];
    const Eigen::Vector2d& uv = normalized_points[static_cast<std::size_t>(index)];
    const Eigen::Vector3d& xyz = world_points[static_cast<std::size_t>(index)];
    const Eigen::Vector4d homogeneous(xyz.x(), xyz.y(), xyz.z(), 1.0);
    design.row(2 * k).setZero();
    design.row(2 * k).template head<4>() = -homogeneous;
    design.row(2 * k).template tail<4>() = uv.x() * homogeneous;
    design.row(2 * k + 1).setZero();
    design.row(2 * k + 1).template segment<4>(4) = -homogeneous;
    design.row(2 * k + 1).template tail<4>() = uv.y() * homogeneous;
  }

  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(design, Eigen::ComputeFullV);
  const Eigen::VectorXd solution = svd.matrixV().col(11);
  Eigen::Matrix<double, 3, 4> projection;
  projection << solution(0), solution(1), solution(2), solution(3),
      solution(4), solution(5), solution(6), solution(7),
      solution(8), solution(9), solution(10), solution(11);

  const Eigen::Matrix3d linear = projection.leftCols<3>();
  const double determinant = linear.determinant();
  if (std::abs(determinant) < 1.0e-15) {
    return false;
  }
  const double scale = std::cbrt(determinant);
  const Eigen::Matrix3d rotation_approx = linear / scale;
  Eigen::Vector3d translation = projection.col(3) / scale;
  if (!rotation_approx.allFinite() || !translation.allFinite()) {
    return false;
  }

  const Eigen::JacobiSVD<Eigen::Matrix3d> rotation_svd(
      rotation_approx, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d U = rotation_svd.matrixU();
  const Eigen::Matrix3d V = rotation_svd.matrixV();
  Eigen::Matrix3d rotation = U * V.transpose();
  if (rotation.determinant() < 0.0) {
    U.col(2) *= -1.0;
    rotation = U * V.transpose();
  }
  if (!rotation.allFinite() || !translation.allFinite()) {
    return false;
  }
  pose.R = rotation;
  pose.t = translation;
  return true;
}

bool triangulate_world_two_views(
    const Eigen::Vector2d& normalized1,
    const Eigen::Vector2d& normalized2,
    const CameraPose& pose1,
    const CameraPose& pose2,
    Eigen::Vector3d& world_point) {
  Eigen::Matrix<double, 3, 4> P1;
  P1.block<3, 3>(0, 0) = pose1.R;
  P1.col(3) = pose1.t;
  Eigen::Matrix<double, 3, 4> P2;
  P2.block<3, 3>(0, 0) = pose2.R;
  P2.col(3) = pose2.t;

  Eigen::Matrix4d design;
  design.row(0) = normalized1.x() * P1.row(2) - P1.row(0);
  design.row(1) = normalized1.y() * P1.row(2) - P1.row(1);
  design.row(2) = normalized2.x() * P2.row(2) - P2.row(0);
  design.row(3) = normalized2.y() * P2.row(2) - P2.row(1);

  const Eigen::JacobiSVD<Eigen::Matrix4d> svd(design, Eigen::ComputeFullV);
  const Eigen::Vector4d homogeneous = svd.matrixV().col(3);
  if (std::abs(homogeneous.w()) < 1.0e-12) {
    return false;
  }
  world_point = homogeneous.head<3>() / homogeneous.w();
  if (!world_point.allFinite()) {
    return false;
  }
  const Eigen::Vector3d point1 = pose1.R * world_point + pose1.t;
  const Eigen::Vector3d point2 = pose2.R * world_point + pose2.t;
  return point1.z() > 1.0e-6 && point2.z() > 1.0e-6;
}

double parallax_degrees(
    const Eigen::Vector3d& world_point,
    const CameraPose& pose1,
    const CameraPose& pose2) {
  const Eigen::Vector3d center1 = -pose1.R.transpose() * pose1.t;
  const Eigen::Vector3d center2 = -pose2.R.transpose() * pose2.t;
  const Eigen::Vector3d ray1 = (world_point - center1).normalized();
  const Eigen::Vector3d ray2 = (world_point - center2).normalized();
  const double cosine = std::clamp(ray1.dot(ray2), -1.0, 1.0);
  return std::acos(cosine) * 180.0 / kPi;
}

int feature_for_image(const PairMatchResult& pair, const Match& match, int image) {
  return image == pair.image_a ? match.query_index : match.train_index;
}

}  // namespace

PnPResult estimate_pose_pnp_ransac(
    const std::vector<Point2D>& points2d_pixels,
    const std::vector<Eigen::Vector3d>& points3d_world,
    const CameraIntrinsics& camera,
    double threshold_px,
    int max_iterations,
    double confidence,
    std::uint32_t seed) {
  PnPResult result;
  const int count = static_cast<int>(std::min(points2d_pixels.size(), points3d_world.size()));
  if (count < 6 || threshold_px <= 0.0 || max_iterations < 1 ||
      !(confidence > 0.0 && confidence < 1.0)) {
    return result;
  }

  std::vector<Eigen::Vector2d> normalized_points(static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i) {
    normalized_points[static_cast<std::size_t>(i)] =
        pixel_to_normalized(points2d_pixels[static_cast<std::size_t>(i)], camera);
  }

  std::vector<Eigen::Vector3d> sampled_points3d(static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i) {
    sampled_points3d[static_cast<std::size_t>(i)] = points3d_world[static_cast<std::size_t>(i)];
  }

  std::mt19937 rng(seed);
  std::uniform_int_distribution<int> distribution(0, count - 1);
  std::vector<int> marks(static_cast<std::size_t>(count), 0);
  int stamp = 0;
  int effective_max = max_iterations;
  bool has_model = false;
  CameraPose best_pose;
  std::vector<int> best_inliers;

  for (int iteration = 0; iteration < effective_max; ++iteration) {
    ++stamp;
    std::vector<int> sample(6);
    for (int k = 0; k < 6; ++k) {
      int index = 0;
      do {
        index = distribution(rng);
      } while (marks[static_cast<std::size_t>(index)] == stamp);
      marks[static_cast<std::size_t>(index)] = stamp;
      sample[static_cast<std::size_t>(k)] = index;
    }

    CameraPose candidate;
    if (!solve_pnp_dlt(normalized_points, sampled_points3d, sample, candidate)) {
      continue;
    }
    std::vector<int> inliers;
    inliers.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
      const double error = reprojection_error_px(
          sampled_points3d[static_cast<std::size_t>(i)],
          candidate,
          points2d_pixels[static_cast<std::size_t>(i)],
          camera);
      if (error <= threshold_px) {
        inliers.push_back(i);
      }
    }
    if (!has_model || inliers.size() > best_inliers.size()) {
      has_model = true;
      best_inliers = inliers;
      best_pose = candidate;
      const double inlier_ratio = static_cast<double>(best_inliers.size()) / count;
      if (inlier_ratio >= 1.0) {
        effective_max = std::min(effective_max, iteration + 1);
      } else {
        const double probability_all_inliers = std::pow(inlier_ratio, 6.0);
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

  if (!has_model || best_inliers.size() < 6) {
    return result;
  }

  CameraPose final_pose = best_pose;
  std::vector<int> final_inliers = best_inliers;
  CameraPose refined_pose;
  if (solve_pnp_dlt(normalized_points, sampled_points3d, best_inliers, refined_pose)) {
    std::vector<int> refined_inliers;
    refined_inliers.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
      const double error = reprojection_error_px(
          sampled_points3d[static_cast<std::size_t>(i)],
          refined_pose,
          points2d_pixels[static_cast<std::size_t>(i)],
          camera);
      if (error <= threshold_px) {
        refined_inliers.push_back(i);
      }
    }
    if (refined_inliers.size() >= 6) {
      final_pose = refined_pose;
      final_inliers = std::move(refined_inliers);
    }
  }

  double error_sum = 0.0;
  for (const int index : final_inliers) {
    error_sum += reprojection_error_px(
        sampled_points3d[static_cast<std::size_t>(index)],
        final_pose,
        points2d_pixels[static_cast<std::size_t>(index)],
        camera);
  }
  result.valid = true;
  result.R = final_pose.R;
  result.t = final_pose.t;
  result.inlier_indices = std::move(final_inliers);
  result.mean_reprojection_error_px =
      result.inlier_indices.empty() ? 0.0 : error_sum / result.inlier_indices.size();
  return result;
}

SfmResult run_incremental_sfm(
    const std::vector<FeatureSet>& features,
    const std::vector<PairMatchResult>& pairs,
    const CameraIntrinsics& camera,
    const SfmOptions& options) {
  SfmResult result;
  const int image_count = static_cast<int>(features.size());
  if (image_count < 2 || options.initial_image_a < 0 || options.initial_image_b < 0 ||
      options.initial_image_a >= image_count || options.initial_image_b >= image_count ||
      options.initial_image_a == options.initial_image_b) {
    return result;
  }

  std::map<std::pair<int, int>, const PairMatchResult*> pair_lookup;
  for (const PairMatchResult& pair : pairs) {
    pair_lookup[{pair.image_a, pair.image_b}] = &pair;
  }

  const int requested_a = std::min(options.initial_image_a, options.initial_image_b);
  const int requested_b = std::max(options.initial_image_a, options.initial_image_b);
  const auto initial_it = pair_lookup.find({requested_a, requested_b});
  if (initial_it == pair_lookup.end()) {
    return result;
  }
  const PairMatchResult& initial_pair = *initial_it->second;
  const int image_a = initial_pair.image_a;
  const int image_b = initial_pair.image_b;
  if (initial_pair.matches.size() < 8) {
    return result;
  }

  std::vector<Point2D> initial_points_a;
  std::vector<Point2D> initial_points_b;
  initial_points_a.reserve(initial_pair.matches.size());
  initial_points_b.reserve(initial_pair.matches.size());
  for (const Match& match : initial_pair.matches) {
    const Keypoint& keypoint_a =
        features[static_cast<std::size_t>(image_a)].keypoints[static_cast<std::size_t>(match.query_index)];
    const Keypoint& keypoint_b =
        features[static_cast<std::size_t>(image_b)].keypoints[static_cast<std::size_t>(match.train_index)];
    initial_points_a.push_back({keypoint_a.x, keypoint_a.y});
    initial_points_b.push_back({keypoint_b.x, keypoint_b.y});
  }

  const TwoViewResult initial_geometry = estimate_two_view_geometry(
      initial_points_a,
      initial_points_b,
      camera,
      options.reprojection_threshold_px,
      options.ransac_max_iterations,
      options.ransac_confidence,
      options.seed);
  if (!initial_geometry.valid ||
      initial_geometry.inlier_indices.size() < static_cast<std::size_t>(options.min_pnp_inliers)) {
    return result;
  }

  result.cameras.assign(static_cast<std::size_t>(image_count), CameraPose{});
  result.registration_inliers.assign(static_cast<std::size_t>(image_count), 0);
  result.registration_reprojection_error_px.assign(static_cast<std::size_t>(image_count), 0.0);

  result.cameras[static_cast<std::size_t>(image_a)].registered = true;
  result.cameras[static_cast<std::size_t>(image_a)].R = Eigen::Matrix3d::Identity();
  result.cameras[static_cast<std::size_t>(image_a)].t = Eigen::Vector3d::Zero();
  result.cameras[static_cast<std::size_t>(image_b)].registered = true;
  result.cameras[static_cast<std::size_t>(image_b)].R = initial_geometry.R;
  result.cameras[static_cast<std::size_t>(image_b)].t = initial_geometry.t;
  result.registered_order = {image_a, image_b};

  std::vector<std::vector<int>> point_for_observation(static_cast<std::size_t>(image_count));
  for (int i = 0; i < image_count; ++i) {
    point_for_observation[static_cast<std::size_t>(i)].assign(
        features[static_cast<std::size_t>(i)].keypoints.size(), -1);
  }

  const auto add_observation = [&](int image, int feature, int point_id) {
    point_for_observation[static_cast<std::size_t>(image)][static_cast<std::size_t>(feature)] = point_id;
    result.points[static_cast<std::size_t>(point_id)].observations.push_back({image, feature});
  };

  for (std::size_t k = 0; k < initial_geometry.inlier_indices.size(); ++k) {
    const int inlier_index = initial_geometry.inlier_indices[k];
    if (inlier_index < 0 ||
        static_cast<std::size_t>(inlier_index) >= initial_pair.matches.size() ||
        k >= initial_geometry.points3d.size()) {
      continue;
    }
    const Match& match = initial_pair.matches[static_cast<std::size_t>(inlier_index)];
    if (match.query_index < 0 || match.train_index < 0) {
      continue;
    }
    if (point_for_observation[static_cast<std::size_t>(image_a)][static_cast<std::size_t>(match.query_index)] != -1 ||
        point_for_observation[static_cast<std::size_t>(image_b)][static_cast<std::size_t>(match.train_index)] != -1) {
      continue;
    }
    Point3D point;
    point.position = initial_geometry.points3d[k];
    const int point_id = static_cast<int>(result.points.size());
    result.points.push_back(point);
    add_observation(image_a, match.query_index, point_id);
    add_observation(image_b, match.train_index, point_id);
  }
  if (result.points.empty()) {
    return result;
  }

  struct Candidate {
    int image = -1;
    std::vector<Point2D> points2d;
    std::vector<Eigen::Vector3d> points3d;
    std::vector<int> registered_neighbors;
  };

  for (int iteration = 0; iteration < image_count; ++iteration) {
    std::vector<Candidate> candidates;
    for (int image = 0; image < image_count; ++image) {
      if (result.cameras[static_cast<std::size_t>(image)].registered) {
        continue;
      }
      const FeatureSet& feature_set = features[static_cast<std::size_t>(image)];
      std::vector<int> feature_to_point(feature_set.keypoints.size(), -1);
      std::vector<int> registered_neighbors;
      for (const PairMatchResult& pair : pairs) {
        int other = -1;
        if (pair.image_a == image) {
          other = pair.image_b;
        } else if (pair.image_b == image) {
          other = pair.image_a;
        } else {
          continue;
        }
        if (other < 0 || other >= image_count ||
            !result.cameras[static_cast<std::size_t>(other)].registered) {
          continue;
        }
        if (pair.matches.size() >= 8) {
          registered_neighbors.push_back(other);
        }
        for (const Match& match : pair.matches) {
          const int feature_here = feature_for_image(pair, match, image);
          const int feature_other = feature_for_image(pair, match, other);
          if (feature_here < 0 || feature_other < 0 ||
              static_cast<std::size_t>(feature_here) >= feature_set.keypoints.size() ||
              static_cast<std::size_t>(feature_other) >=
                  features[static_cast<std::size_t>(other)].keypoints.size()) {
            continue;
          }
          const int point_id =
              point_for_observation[static_cast<std::size_t>(other)][static_cast<std::size_t>(feature_other)];
          if (point_id < 0) {
            continue;
          }
          int& slot = feature_to_point[static_cast<std::size_t>(feature_here)];
          if (slot == -1) {
            slot = point_id;
          } else if (slot != point_id) {
            slot = -2;
          }
        }
      }

      Candidate candidate;
      candidate.image = image;
      for (std::size_t feature = 0; feature < feature_to_point.size(); ++feature) {
        const int point_id = feature_to_point[feature];
        if (point_id < 0 || static_cast<std::size_t>(point_id) >= result.points.size()) {
          continue;
        }
        const Keypoint& keypoint = feature_set.keypoints[feature];
        candidate.points2d.push_back({keypoint.x, keypoint.y});
        candidate.points3d.push_back(result.points[static_cast<std::size_t>(point_id)].position);
      }
      candidate.registered_neighbors = std::move(registered_neighbors);
      if (static_cast<int>(candidate.points2d.size()) >= options.min_pnp_correspondences ||
          !candidate.registered_neighbors.empty()) {
        candidates.push_back(std::move(candidate));
      }
    }

    if (candidates.empty()) {
      break;
    }
    std::sort(candidates.begin(), candidates.end(), [](const Candidate& lhs, const Candidate& rhs) {
      return lhs.points2d.size() > rhs.points2d.size();
    });

    Candidate selected;
    PnPResult selected_pose;
    for (const Candidate& candidate : candidates) {
      const std::uint32_t seed =
          options.seed + static_cast<std::uint32_t>(candidate.image * 7919);
      if (static_cast<int>(candidate.points2d.size()) >= options.min_pnp_correspondences) {
        const PnPResult pose = estimate_pose_pnp_ransac(
            candidate.points2d,
            candidate.points3d,
            camera,
            options.reprojection_threshold_px,
            options.ransac_max_iterations,
            options.ransac_confidence,
            seed);
        if (pose.valid && static_cast<int>(pose.inlier_indices.size()) >= options.min_pnp_inliers) {
          selected = candidate;
          selected_pose = pose;
          break;
        }
      }

      for (const int neighbor : candidate.registered_neighbors) {
        if (neighbor < 0 || neighbor >= image_count ||
            !result.cameras[static_cast<std::size_t>(neighbor)].registered) {
          continue;
        }
        const auto pair_it = pair_lookup.find(
            {std::min(candidate.image, neighbor), std::max(candidate.image, neighbor)});
        if (pair_it == pair_lookup.end()) {
          continue;
        }
        const PairMatchResult& pair = *pair_it->second;
        if (pair.matches.size() < 8) {
          continue;
        }
        std::vector<Point2D> points_a;
        std::vector<Point2D> points_b;
        points_a.reserve(pair.matches.size());
        points_b.reserve(pair.matches.size());
        for (const Match& match : pair.matches) {
          const Keypoint& keypoint_a =
              features[static_cast<std::size_t>(pair.image_a)].keypoints[static_cast<std::size_t>(match.query_index)];
          const Keypoint& keypoint_b =
              features[static_cast<std::size_t>(pair.image_b)].keypoints[static_cast<std::size_t>(match.train_index)];
          points_a.push_back({keypoint_a.x, keypoint_a.y});
          points_b.push_back({keypoint_b.x, keypoint_b.y});
        }
        const std::uint32_t relative_seed =
            options.seed + static_cast<std::uint32_t>((candidate.image + 1) * 7919 +
                                                      (neighbor + 1) * 104729);
        const TwoViewResult relative = estimate_two_view_geometry(
            points_a,
            points_b,
            camera,
            options.reprojection_threshold_px,
            options.ransac_max_iterations,
            options.ransac_confidence,
            relative_seed);
        if (!relative.valid || relative.inlier_indices.size() < 8) {
          continue;
        }

        Eigen::Matrix3d R_ur;
        Eigen::Vector3d t_ur;
        if (candidate.image == pair.image_a && neighbor == pair.image_b) {
          R_ur = relative.R;
          t_ur = relative.t;
        } else {
          R_ur = relative.R.transpose();
          t_ur = -relative.R.transpose() * relative.t;
        }
        const CameraPose& neighbor_pose =
            result.cameras[static_cast<std::size_t>(neighbor)];
        const Eigen::Matrix3d candidate_R = R_ur.transpose() * neighbor_pose.R;
        const Eigen::Vector3d base_t = R_ur.transpose() * neighbor_pose.t;
        const Eigen::Vector3d direction = R_ur.transpose() * t_ur;

        int reprojection_inliers = 0;
        double reprojection_sum = 0.0;
        double best_scale = 1.0;
        if (!candidate.points2d.empty()) {
          int best_inliers = -1;
          double best_error_sum = kInfinity;
          for (int step = 0; step <= 196; ++step) {
            const double scale = 0.1 + 0.025 * step;
            CameraPose scale_pose;
            scale_pose.R = candidate_R;
            scale_pose.t = base_t - scale * direction;
            int inlier_count = 0;
            double error_sum = 0.0;
            for (std::size_t k = 0; k < candidate.points2d.size(); ++k) {
              const double error = reprojection_error_px(
                  candidate.points3d[k], scale_pose, candidate.points2d[k], camera);
              if (std::isfinite(error) && error <= options.reprojection_threshold_px) {
                ++inlier_count;
                error_sum += error;
              }
            }
            if (inlier_count > best_inliers ||
                (inlier_count == best_inliers && error_sum < best_error_sum)) {
              best_inliers = inlier_count;
              best_error_sum = error_sum;
              best_scale = scale;
            }
          }
          const double low = std::max(0.05, best_scale - 0.025);
          const double high = best_scale + 0.025;
          for (int step = 0; step <= 50; ++step) {
            const double scale = low + (high - low) * static_cast<double>(step) / 50.0;
            CameraPose scale_pose;
            scale_pose.R = candidate_R;
            scale_pose.t = base_t - scale * direction;
            int inlier_count = 0;
            double error_sum = 0.0;
            for (std::size_t k = 0; k < candidate.points2d.size(); ++k) {
              const double error = reprojection_error_px(
                  candidate.points3d[k], scale_pose, candidate.points2d[k], camera);
              if (std::isfinite(error) && error <= options.reprojection_threshold_px) {
                ++inlier_count;
                error_sum += error;
              }
            }
            if (inlier_count > best_inliers ||
                (inlier_count == best_inliers && error_sum < best_error_sum)) {
              best_inliers = inlier_count;
              best_error_sum = error_sum;
              best_scale = scale;
            }
          }
        }

        const Eigen::Vector3d candidate_t = base_t - best_scale * direction;
        for (std::size_t k = 0; k < candidate.points2d.size(); ++k) {
          CameraPose candidate_pose;
          candidate_pose.R = candidate_R;
          candidate_pose.t = candidate_t;
          const double error = reprojection_error_px(
              candidate.points3d[k], candidate_pose, candidate.points2d[k], camera);
          if (std::isfinite(error) && error <= options.reprojection_threshold_px) {
            ++reprojection_inliers;
            reprojection_sum += error;
          }
        }
        const bool accept = candidate.points2d.empty()
                                ? relative.inlier_indices.size() >= 8
                                : (reprojection_inliers >= options.min_pnp_inliers ||
                                   (relative.inlier_indices.size() >= 12 &&
                                    reprojection_inliers >= 4));
        if (accept) {
          selected = candidate;
          selected_pose.valid = true;
          selected_pose.R = candidate_R;
          selected_pose.t = candidate_t;
          selected_pose.inlier_indices.assign(
              static_cast<std::size_t>(reprojection_inliers), 0);
          selected_pose.mean_reprojection_error_px =
              reprojection_inliers > 0
                  ? reprojection_sum / static_cast<double>(reprojection_inliers)
                  : 0.0;
          break;
        }
      }
      if (selected.image >= 0) {
        break;
      }
    }
    if (selected.image < 0) {
      break;
    }

    const int image = selected.image;
    CameraPose& camera_pose = result.cameras[static_cast<std::size_t>(image)];
    camera_pose.registered = true;
    camera_pose.R = selected_pose.R;
    camera_pose.t = selected_pose.t;
    result.registration_inliers[static_cast<std::size_t>(image)] =
        static_cast<int>(selected_pose.inlier_indices.size());
    result.registration_reprojection_error_px[static_cast<std::size_t>(image)] =
        selected_pose.mean_reprojection_error_px;
    result.registered_order.push_back(image);

    for (const PairMatchResult& pair : pairs) {
      int other = -1;
      if (pair.image_a == image) {
        other = pair.image_b;
      } else if (pair.image_b == image) {
        other = pair.image_a;
      } else {
        continue;
      }
      if (other < 0 || other >= image_count || other == image ||
          !result.cameras[static_cast<std::size_t>(other)].registered) {
        continue;
      }
      for (const Match& match : pair.matches) {
        const int feature_here = feature_for_image(pair, match, image);
        const int feature_other = feature_for_image(pair, match, other);
        if (feature_here < 0 || feature_other < 0 ||
            static_cast<std::size_t>(feature_here) >=
                features[static_cast<std::size_t>(image)].keypoints.size() ||
            static_cast<std::size_t>(feature_other) >=
                features[static_cast<std::size_t>(other)].keypoints.size()) {
          continue;
        }
        const int point_here =
            point_for_observation[static_cast<std::size_t>(image)][static_cast<std::size_t>(feature_here)];
        const int point_other =
            point_for_observation[static_cast<std::size_t>(other)][static_cast<std::size_t>(feature_other)];

        if (point_other >= 0) {
          if (point_here == -1) {
            const double error = reprojection_error_px(
                result.points[static_cast<std::size_t>(point_other)].position,
                camera_pose,
                features[static_cast<std::size_t>(image)].keypoints[static_cast<std::size_t>(feature_here)],
                camera);
            if (std::isfinite(error) && error <= options.reprojection_threshold_px) {
              add_observation(image, feature_here, point_other);
            }
          }
        } else if (point_here >= 0) {
          const double error = reprojection_error_px(
              result.points[static_cast<std::size_t>(point_here)].position,
              result.cameras[static_cast<std::size_t>(other)],
              features[static_cast<std::size_t>(other)].keypoints[static_cast<std::size_t>(feature_other)],
              camera);
          if (std::isfinite(error) && error <= options.reprojection_threshold_px) {
            add_observation(other, feature_other, point_here);
          }
        } else {
          const Eigen::Vector2d normalized_here = pixel_to_normalized(
              Point2D{
                  features[static_cast<std::size_t>(image)].keypoints[static_cast<std::size_t>(feature_here)].x,
                  features[static_cast<std::size_t>(image)].keypoints[static_cast<std::size_t>(feature_here)].y},
              camera);
          const Eigen::Vector2d normalized_other = pixel_to_normalized(
              Point2D{
                  features[static_cast<std::size_t>(other)].keypoints[static_cast<std::size_t>(feature_other)].x,
                  features[static_cast<std::size_t>(other)].keypoints[static_cast<std::size_t>(feature_other)].y},
              camera);
          Eigen::Vector3d world_point;
          if (!triangulate_world_two_views(
                  normalized_here,
                  normalized_other,
                  camera_pose,
                  result.cameras[static_cast<std::size_t>(other)],
                  world_point)) {
            continue;
          }
          const double error_here = reprojection_error_px(
              world_point,
              camera_pose,
              features[static_cast<std::size_t>(image)].keypoints[static_cast<std::size_t>(feature_here)],
              camera);
          const double error_other = reprojection_error_px(
              world_point,
              result.cameras[static_cast<std::size_t>(other)],
              features[static_cast<std::size_t>(other)].keypoints[static_cast<std::size_t>(feature_other)],
              camera);
          const double parallax = parallax_degrees(
              world_point,
              camera_pose,
              result.cameras[static_cast<std::size_t>(other)]);
          if (!std::isfinite(error_here) || !std::isfinite(error_other) ||
              error_here > options.reprojection_threshold_px ||
              error_other > options.reprojection_threshold_px ||
              !std::isfinite(parallax) || parallax < options.min_parallax_deg) {
            continue;
          }
          Point3D point;
          point.position = world_point;
          const int point_id = static_cast<int>(result.points.size());
          result.points.push_back(point);
          add_observation(image, feature_here, point_id);
          add_observation(other, feature_other, point_id);
        }
      }
    }
  }

  double error_sum = 0.0;
  std::size_t error_count = 0;
  for (const Point3D& point : result.points) {
    for (const Observation& observation : point.observations) {
      if (observation.image < 0 || observation.image >= image_count ||
          observation.feature < 0 ||
          static_cast<std::size_t>(observation.feature) >=
              features[static_cast<std::size_t>(observation.image)].keypoints.size()) {
        continue;
      }
      const double error = reprojection_error_px(
          point.position,
          result.cameras[static_cast<std::size_t>(observation.image)],
          features[static_cast<std::size_t>(observation.image)].keypoints[static_cast<std::size_t>(observation.feature)],
          camera);
      if (std::isfinite(error)) {
        error_sum += error;
        ++error_count;
      }
    }
  }
  result.mean_reprojection_error_px =
      error_count > 0 ? error_sum / static_cast<double>(error_count) : 0.0;
  result.valid = result.registered_order.size() >= 2 && !result.points.empty();
  return result;
}

}  // namespace scanner
