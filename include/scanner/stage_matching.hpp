#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "scanner/config.hpp"
#include "scanner/matching.hpp"
#include "scanner/types.hpp"

namespace scanner {

struct MatchingStageResult {
  std::vector<PairMatchResult> pair_results;
  std::size_t pair_count = 0;
  std::size_t total_matches = 0;
  std::size_t best_match_count = 0;
  std::string best_pair;
  double elapsed_ms = 0.0;
};

MatchingStageResult run_matching_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const std::filesystem::path& output_dir);

}  // namespace scanner
