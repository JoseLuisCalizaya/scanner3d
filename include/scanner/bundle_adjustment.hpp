#pragma once

#include <vector>

#include "scanner/features.hpp"
#include "scanner/geometry.hpp"
#include "scanner/sfm.hpp"

namespace scanner {

struct BundleAdjustmentOptions {
  double huber_delta_px = 2.0;
  int max_iterations = 20;
  double lambda_initial = 1.0e-3;
  double lambda_factor = 10.0;
  double tolerance = 1.0e-3;
  int fixed_image = -1;
};

struct BundleAdjustmentResult {
  bool valid = false;
  bool converged = false;
  int iterations = 0;
  double initial_cost = 0.0;
  double final_cost = 0.0;
  double initial_mean_reprojection_error_px = 0.0;
  double final_mean_reprojection_error_px = 0.0;
  double final_median_reprojection_error_px = 0.0;
  double final_max_reprojection_error_px = 0.0;
  std::vector<double> cost_history;
  std::vector<double> mean_error_history;
  SfmResult reconstruction;
};

BundleAdjustmentResult run_bundle_adjustment(
    const SfmResult& input,
    const std::vector<FeatureSet>& features,
    const CameraIntrinsics& camera,
    const BundleAdjustmentOptions& options);

}  // namespace scanner
