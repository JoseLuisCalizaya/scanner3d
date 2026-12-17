#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "scanner/config.hpp"
#include "scanner/features.hpp"
#include "scanner/matching.hpp"
#include "scanner/sfm.hpp"
#include "scanner/stage_geometry.hpp"

namespace scanner {

struct SfmStageResult {
  bool valid = false;
  std::size_t total_images = 0;
  std::size_t images_registered = 0;
  std::size_t points3d = 0;
  double mean_reprojection_error_px = 0.0;
  double elapsed_ms = 0.0;
  SfmResult reconstruction;
};

SfmStageResult run_sfm_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const std::vector<PairMatchResult>& pair_results,
    const GeometryStageResult& geometry_result,
    const std::filesystem::path& output_dir);

}  // namespace scanner
