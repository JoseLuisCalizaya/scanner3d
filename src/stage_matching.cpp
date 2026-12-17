#include "scanner/stage_matching.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace scanner {

MatchingStageResult run_matching_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const std::filesystem::path& output_dir) {
  namespace fs = std::filesystem;
  const fs::path matches_dir = output_dir / "matches";
  fs::create_directories(matches_dir);

  const auto match_start = std::chrono::steady_clock::now();
  std::vector<PairMatchResult> pair_results =
      match_image_pairs(feature_sets, config.max_pair_gap, config.match_ratio);

  MatchingStageResult result;
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - match_start).count();
  result.pair_count = pair_results.size();

  const fs::path matches_stats_path = output_dir / "matches_stats.csv";
  std::ofstream matches_stats(matches_stats_path);
  if (!matches_stats) {
    throw std::runtime_error("no se pudo escribir: " + matches_stats_path.string());
  }
  matches_stats << "image_a,image_b,gap,matches\n";

  std::cout << "\nMatching de pares:\n";
  for (const PairMatchResult& pair : pair_results) {
    const fs::path path_a(images[static_cast<std::size_t>(pair.image_a)]);
    const fs::path path_b(images[static_cast<std::size_t>(pair.image_b)]);
    const std::string name_a = path_a.stem().string();
    const std::string name_b = path_b.stem().string();
    const std::size_t count = pair.matches.size();
    result.total_matches += count;
    if (count > result.best_match_count) {
      result.best_match_count = count;
      result.best_pair = name_a + "-" + name_b;
    }
    matches_stats << path_a.filename().string() << ',' << path_b.filename().string() << ','
                  << pair.gap << ',' << count << '\n';
    std::cout << "  " << std::left << std::setw(8) << name_a << " -> " << std::setw(8)
              << name_b << std::right << " gap=" << pair.gap << " matches=" << count << '\n';
    if (pair.image_a == 0 || pair.image_b == 0) {
      const fs::path match_preview = matches_dir / (name_a + "__" + name_b + ".png");
      save_matches_preview(
          images[static_cast<std::size_t>(pair.image_a)],
          images[static_cast<std::size_t>(pair.image_b)],
          feature_sets[static_cast<std::size_t>(pair.image_a)],
          feature_sets[static_cast<std::size_t>(pair.image_b)],
          pair.matches,
          match_preview.string());
    }
  }
  result.pair_results = std::move(pair_results);
  return result;
}

}  // namespace scanner
