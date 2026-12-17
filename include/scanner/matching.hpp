#pragma once

#include <string>
#include <vector>

#include "scanner/types.hpp"

namespace scanner {

struct Match {
  int query_index = -1;
  int train_index = -1;
  float distance = 0.0f;
};

struct PairMatchResult {
  int image_a = -1;
  int image_b = -1;
  int gap = 0;
  std::vector<Match> matches;
};

std::vector<Match> match_features(
    const FeatureSet& query,
    const FeatureSet& train,
    double ratio);

std::vector<PairMatchResult> match_image_pairs(
    const std::vector<FeatureSet>& features,
    int max_pair_gap,
    double ratio);

void save_matches_preview(
    const std::string& image_path_a,
    const std::string& image_path_b,
    const FeatureSet& features_a,
    const FeatureSet& features_b,
    const std::vector<Match>& matches,
    const std::string& output_path);

}  // namespace scanner
