#include "scanner/stage_features.hpp"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "scanner/features.hpp"
#include "scanner/image_io.hpp"

namespace scanner {

FeatureStageResult run_feature_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::filesystem::path& output_dir) {
  namespace fs = std::filesystem;
  const fs::path preview_dir = output_dir / "previews";
  fs::create_directories(preview_dir);

  const fs::path stats_path = output_dir / "features_stats.csv";
  std::ofstream stats(stats_path);
  if (!stats) {
    throw std::runtime_error("no se pudo escribir: " + stats_path.string());
  }
  stats << "image,width,height,keypoints,time_ms\n";

  FeatureStageResult result;
  result.min_keypoints = std::numeric_limits<std::size_t>::max();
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

}  // namespace scanner
