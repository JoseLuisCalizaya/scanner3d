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
#include "scanner/geometry.hpp"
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
  std::vector<PairMatchResult> pair_results;
  std::size_t pair_count = 0;
  std::size_t total_matches = 0;
  std::size_t best_match_count = 0;
  std::string best_pair;
  double elapsed_ms = 0.0;
};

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

GeometryStageResult run_geometry_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const std::vector<PairMatchResult>& pair_results,
    const fs::path& output_dir) {
  const fs::path geometry_stats_path = output_dir / "geometry_stats.csv";
  std::ofstream stats(geometry_stats_path);
  if (!stats) {
    throw std::runtime_error("no se pudo escribir: " + geometry_stats_path.string());
  }
  stats << "image_a,image_b,gap,matches,inliers,inlier_ratio,"
           "mean_reprojection_error_px,median_parallax_deg,valid\n";

  const CameraIntrinsics camera{config.fx, config.fy, config.cx, config.cy};
  GeometryStageResult result;
  result.pairs_evaluated = pair_results.size();
  double best_score = -1.0;

  const auto start = std::chrono::steady_clock::now();
  for (const PairMatchResult& pair : pair_results) {
    const std::size_t index_a = static_cast<std::size_t>(pair.image_a);
    const std::size_t index_b = static_cast<std::size_t>(pair.image_b);
    const fs::path path_a(images[index_a]);
    const fs::path path_b(images[index_b]);
    const std::size_t match_count = pair.matches.size();

    TwoViewResult geometry;
    if (match_count >= 8 && index_a < feature_sets.size() && index_b < feature_sets.size()) {
      std::vector<Point2D> points1;
      std::vector<Point2D> points2;
      points1.reserve(match_count);
      points2.reserve(match_count);
      for (const Match& match : pair.matches) {
        const Keypoint& keypoint_a =
            feature_sets[index_a].keypoints[static_cast<std::size_t>(match.query_index)];
        const Keypoint& keypoint_b =
            feature_sets[index_b].keypoints[static_cast<std::size_t>(match.train_index)];
        points1.push_back({keypoint_a.x, keypoint_a.y});
        points2.push_back({keypoint_b.x, keypoint_b.y});
      }
      const std::uint32_t seed = 10007u +
                                 static_cast<std::uint32_t>(pair.image_a * 131 + pair.image_b * 17);
      geometry = estimate_two_view_geometry(
          points1,
          points2,
          camera,
          config.ransac_threshold_px,
          config.ransac_max_iterations,
          config.ransac_confidence,
          seed);
    }

    const std::size_t inliers = geometry.valid ? geometry.inlier_indices.size() : 0;
    const double inlier_ratio =
        match_count > 0 ? static_cast<double>(inliers) / static_cast<double>(match_count) : 0.0;
    if (geometry.valid) {
      ++result.valid_pairs;
    }
    stats << path_a.filename().string() << ',' << path_b.filename().string() << ','
          << pair.gap << ',' << match_count << ',' << inliers << ',' << std::fixed
          << std::setprecision(4) << inlier_ratio << ','
          << (geometry.valid ? geometry.mean_reprojection_error_px : 0.0) << ','
          << (geometry.valid ? geometry.median_parallax_deg : 0.0) << ','
          << (geometry.valid ? 1 : 0) << '\n';

    if (geometry.valid && inliers >= 12 && geometry.median_parallax_deg >= 0.5 &&
        geometry.mean_reprojection_error_px <= config.ransac_threshold_px) {
      const double score =
          static_cast<double>(inliers) * std::min(geometry.median_parallax_deg, 20.0);
      if (score > best_score) {
        best_score = score;
        result.best_image_a = pair.image_a;
        result.best_image_b = pair.image_b;
        result.best_gap = pair.gap;
        result.best_matches = match_count;
        result.best_inliers = inliers;
        result.best_reprojection_error_px = geometry.mean_reprojection_error_px;
        result.best_parallax_deg = geometry.median_parallax_deg;
        result.best_score = score;
      }
    }
  }
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();

  const fs::path summary_path = output_dir / "geometry_summary.json";
  std::ofstream summary(summary_path);
  if (!summary) {
    throw std::runtime_error("no se pudo escribir: " + summary_path.string());
  }
  summary << "{\n";
  summary << "  \"pairs_evaluated\": " << result.pairs_evaluated << ",\n";
  summary << "  \"valid_pairs\": " << result.valid_pairs << ",\n";
  summary << "  \"threshold_px\": " << config.ransac_threshold_px << ",\n";
  summary << "  \"max_iterations\": " << config.ransac_max_iterations << ",\n";
  summary << "  \"confidence\": " << config.ransac_confidence << ",\n";
  if (result.best_image_a >= 0 && result.best_image_b >= 0) {
    summary << "  \"candidate_initial_pair\": {\n";
    summary << "    \"image_a\": "
            << std::quoted(fs::path(images[static_cast<std::size_t>(result.best_image_a)])
                               .filename()
                               .string())
            << ",\n";
    summary << "    \"image_b\": "
            << std::quoted(fs::path(images[static_cast<std::size_t>(result.best_image_b)])
                               .filename()
                               .string())
            << ",\n";
    summary << "    \"gap\": " << result.best_gap << ",\n";
    summary << "    \"matches\": " << result.best_matches << ",\n";
    summary << "    \"inliers\": " << result.best_inliers << ",\n";
    summary << "    \"mean_reprojection_error_px\": " << result.best_reprojection_error_px << ",\n";
    summary << "    \"median_parallax_deg\": " << result.best_parallax_deg << ",\n";
    summary << "    \"score\": " << result.best_score << "\n";
    summary << "  }\n";
  } else {
    summary << "  \"candidate_initial_pair\": null\n";
  }
  summary << "}\n";

  std::cout << "\nGeometria de pares:\n";
  std::cout << "  pares evaluados: " << result.pairs_evaluated << '\n';
  std::cout << "  pares validos: " << result.valid_pairs << '\n';
  if (result.best_image_a >= 0 && result.best_image_b >= 0) {
    const fs::path path_a(images[static_cast<std::size_t>(result.best_image_a)]);
    const fs::path path_b(images[static_cast<std::size_t>(result.best_image_b)]);
    std::cout << "  par inicial candidato: " << path_a.stem().string() << '-' << path_b.stem().string()
              << " gap=" << result.best_gap << " inliers=" << result.best_inliers
              << " reproj=" << std::fixed << std::setprecision(3)
              << result.best_reprojection_error_px << " px parallax="
              << result.best_parallax_deg << " deg\n";
  } else {
    std::cout << "  par inicial candidato: ninguno\n";
  }
  std::cout << "  tiempo geometria: " << std::fixed << std::setprecision(1)
            << result.elapsed_ms << " ms\n";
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
  std::cout << "Geometria: ransac_threshold_px=" << config.ransac_threshold_px
            << " max_iterations=" << config.ransac_max_iterations
            << " confidence=" << config.ransac_confidence << '\n';

  const FeatureStageResult feature_result = run_feature_stage(config, images, output_dir);
  MatchingStageResult matching_result =
      run_matching_stage(config, images, feature_result.feature_sets, output_dir);
  const GeometryStageResult geometry_result = run_geometry_stage(
      config,
      images,
      feature_result.feature_sets,
      matching_result.pair_results,
      output_dir);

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
  std::cout << "\nResumen geometry:\n";
  std::cout << "  pares evaluados: " << geometry_result.pairs_evaluated << '\n';
  std::cout << "  pares validos: " << geometry_result.valid_pairs << '\n';
  if (geometry_result.best_image_a >= 0 && geometry_result.best_image_b >= 0) {
    const fs::path path_a(images[static_cast<std::size_t>(geometry_result.best_image_a)]);
    const fs::path path_b(images[static_cast<std::size_t>(geometry_result.best_image_b)]);
    std::cout << "  par inicial candidato: " << path_a.stem().string() << '-'
              << path_b.stem().string() << " (gap=" << geometry_result.best_gap
              << ", inliers=" << geometry_result.best_inliers
              << ", reproj=" << std::fixed << std::setprecision(3)
              << geometry_result.best_reprojection_error_px << " px, parallax="
              << geometry_result.best_parallax_deg << " deg)\n";
  } else {
    std::cout << "  par inicial candidato: ninguno\n";
  }
  std::cout << "  tiempo geometria: " << std::fixed << std::setprecision(1)
            << geometry_result.elapsed_ms << " ms\n";
  std::cout << "\nSalidas:\n";
  std::cout << "  features: " << (output_dir / "features_stats.csv").string() << '\n';
  std::cout << "  keypoints: " << (output_dir / "previews").string() << '\n';
  std::cout << "  matches: " << (output_dir / "matches_stats.csv").string() << '\n';
  std::cout << "  vistas de matches: " << (output_dir / "matches").string() << '\n';
  std::cout << "  geometria: " << (output_dir / "geometry_stats.csv").string() << '\n';
  std::cout << "  resumen geometria: " << (output_dir / "geometry_summary.json").string() << '\n';
  std::cout << "  tiempo total: " << total_wall_ms << " ms\n";
}

}  // namespace scanner
