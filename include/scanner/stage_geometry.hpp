#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "scanner/config.hpp"
#include "scanner/features.hpp"
#include "scanner/matching.hpp"

namespace scanner {

struct GeometryStageResult {
  std::size_t pairs_evaluated = 0;
  std::size_t valid_pairs = 0;
  int best_image_a = -1;
  int best_image_b = -1;
  int best_gap = 0;
  std::size_t best_matches = 0;
  std::size_t best_inliers = 0;
  double best_reprojection_error_px = 0.0;
  double best_parallax_deg = 0.0;
  double best_score = 0.0;
  double elapsed_ms = 0.0;
};

GeometryStageResult run_geometry_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const std::vector<PairMatchResult>& pair_results,
    const std::filesystem::path& output_dir);

}  // namespace scanner
