#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "scanner/config.hpp"
#include "scanner/types.hpp"

namespace scanner {

struct FeatureStageResult {
  std::vector<FeatureSet> feature_sets;
  std::size_t total_keypoints = 0;
  std::size_t min_keypoints = 0;
  std::size_t max_keypoints = 0;
  double elapsed_ms = 0.0;
};

FeatureStageResult run_feature_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::filesystem::path& output_dir);

}  // namespace scanner
