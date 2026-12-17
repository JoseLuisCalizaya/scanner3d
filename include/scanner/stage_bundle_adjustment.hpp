#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "scanner/bundle_adjustment.hpp"
#include "scanner/config.hpp"
#include "scanner/features.hpp"
#include "scanner/sfm.hpp"

namespace scanner {

struct BundleAdjustmentStageResult {
  bool valid = false;
  bool converged = false;
  int iterations = 0;
  std::size_t images_registered = 0;
  std::size_t points3d = 0;
  double initial_cost = 0.0;
  double final_cost = 0.0;
  double initial_mean_reprojection_error_px = 0.0;
  double final_mean_reprojection_error_px = 0.0;
  double final_median_reprojection_error_px = 0.0;
  double final_max_reprojection_error_px = 0.0;
  double elapsed_ms = 0.0;
  SfmResult reconstruction;
};

BundleAdjustmentStageResult run_bundle_adjustment_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const SfmResult& sfm_result,
    const std::filesystem::path& output_dir);

}  // namespace scanner
