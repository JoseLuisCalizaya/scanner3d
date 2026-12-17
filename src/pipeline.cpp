#include "scanner/pipeline.hpp"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "scanner/features.hpp"
#include "scanner/image_io.hpp"
#include "scanner/matching.hpp"
#include "scanner/types.hpp"
#include "scanner/version.hpp"

namespace scanner {
namespace {

namespace fs = std::filesystem;

struct FeatureStageResult {
  std::vector<FeatureSet> feature_sets;
  std::size_t total_keypoints = 0;
  std::size_t min_keypoints = std::numeric_limits<std::size_t>::max();
  std::size_t max_keypoints = 0;
  double elapsed_ms = 0.0;
};

struct MatchingStageResult {
  std::size_t pair_count = 0;
  std::size_t total_matches = 0;
  std::size_t best_match_count = 0;
  std::string best_pair;
  double elapsed_ms = 0.0;
};

FeatureStageResult run_feature_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const fs::path& output_dir) {
  const fs::path preview_dir = output_dir / "previews";
  fs::create_directories(preview_dir);

  const fs::path stats_path = output_dir / "features_stats.csv";
  std::ofstream stats(stats_path);
  if (!stats) {
    throw std::runtime_error("no se pudo escribir: " + stats_path.string());
  }
  stats << "image,width,height,keypoints,time_ms\n";

  FeatureStageResult result;
  result.feature_sets.reserve(images.size());

  for (std::size_t i = 0; i < images.size(); ++i) {
    const std::string& image_path = images[i];
    const auto start = std::chrono::steady_clock::now();
    const GrayImage gray = load_gray_image(image_path);
    if (gray.width != config.image_width || gray.height != config.image_height) {
      throw std::runtime_error(
          image_path + ": tamano " + std::to_string(gray.width) + "x" +
          std::to_string(gray.height) + " no coincide con config " +
          std::to_string(config.image_width) + "x" + std::to_string(config.image_height));
    }
    FeatureSet features = detect_features(gray, config);
    const auto elapsed = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start);
    const double ms = elapsed.count();
    result.elapsed_ms += ms;

    const fs::path source_path(image_path);
    const fs::path preview_path = preview_dir / ("keypoints_" + source_path.stem().string() + ".png");
    save_keypoint_preview(image_path, features, preview_path.string());

    const std::size_t count = features.keypoints.size();
    result.total_keypoints += count;
    result.min_keypoints = std::min(result.min_keypoints, count);
    result.max_keypoints = std::max(result.max_keypoints, count);
    stats << source_path.filename().string() << ',' << features.width << ',' << features.height
          << ',' << count << ',' << std::fixed << std::setprecision(2) << ms << '\n';
    result.feature_sets.push_back(std::move(features));

    std::cout << '[' << std::setw(2) << (i + 1) << '/' << images.size() << "] "
              << std::left << std::setw(14) << source_path.filename().string() << std::right
              << " keypoints=" << count << " time=" << std::fixed << std::setprecision(1)
              << ms << "ms\n";
  }
  return result;
}

MatchingStageResult run_matching_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const fs::path& output_dir) {
  const fs::path matches_dir = output_dir / "matches";
  fs::create_directories(matches_dir);

  const auto match_start = std::chrono::steady_clock::now();
  const std::vector<PairMatchResult> pair_results =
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
  return result;
}

}  // namespace

void run_pipeline(const Config& config) {
  const std::vector<std::string> images = list_images(config.images_dir);
  const fs::path output_dir(config.output_dir);
  fs::create_directories(output_dir);

  const auto total_start = std::chrono::steady_clock::now();

  std::cout << "scanner3d " << kVersionMajor << '.' << kVersionMinor << '.'
            << kVersionPatch << '\n';
  std::cout << "Imagenes: " << images.size() << " en " << config.images_dir << '\n';
  std::cout << "Camara: fx=" << config.fx << " fy=" << config.fy << " cx=" << config.cx
            << " cy=" << config.cy << " k1=" << config.k1 << " k2=" << config.k2 << '\n';
  std::cout << "Features: max=" << config.max_features << " quality=" << config.quality_level
            << " min_distance=" << config.min_distance
            << " descriptor_radius=" << config.descriptor_radius << '\n';
  std::cout << "Matching: max_pair_gap=" << config.max_pair_gap
            << " ratio=" << config.match_ratio << '\n';

  const FeatureStageResult feature_result = run_feature_stage(config, images, output_dir);
  const MatchingStageResult matching_result =
      run_matching_stage(config, images, feature_result.feature_sets, output_dir);

  const double total_wall_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - total_start).count();

  std::cout << "\nResumen features:\n";
  std::cout << "  imagenes: " << images.size() << '\n';
  std::cout << "  keypoints totales: " << feature_result.total_keypoints << '\n';
  std::cout << "  keypoints promedio: "
            << (images.empty() ? 0.0
                               : static_cast<double>(feature_result.total_keypoints) / images.size())
            << '\n';
  std::cout << "  keypoints min/max: " << feature_result.min_keypoints << '/'
            << feature_result.max_keypoints << '\n';
  std::cout << "  tiempo deteccion: " << std::fixed << std::setprecision(1)
            << feature_result.elapsed_ms << " ms\n";
  std::cout << "\nResumen matching:\n";
  std::cout << "  pares: " << matching_result.pair_count << '\n';
  std::cout << "  matches totales: " << matching_result.total_matches << '\n';
  std::cout << "  matches promedio: "
            << (matching_result.pair_count == 0
                    ? 0.0
                    : static_cast<double>(matching_result.total_matches) /
                          matching_result.pair_count)
            << '\n';
  std::cout << "  mejor par: " << matching_result.best_pair << " ("
            << matching_result.best_match_count << " matches)\n";
  std::cout << "  tiempo matching: " << matching_result.elapsed_ms << " ms\n";
  std::cout << "\nSalidas:\n";
  std::cout << "  features: " << (output_dir / "features_stats.csv").string() << '\n';
  std::cout << "  keypoints: " << (output_dir / "previews").string() << '\n';
  std::cout << "  matches: " << (output_dir / "matches_stats.csv").string() << '\n';
  std::cout << "  vistas de matches: " << (output_dir / "matches").string() << '\n';
  std::cout << "  tiempo total: " << total_wall_ms << " ms\n";
}

}  // namespace scanner
