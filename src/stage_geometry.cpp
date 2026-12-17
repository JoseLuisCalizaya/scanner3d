#include "scanner/stage_geometry.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "scanner/geometry.hpp"

namespace scanner {

GeometryStageResult run_geometry_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const std::vector<PairMatchResult>& pair_results,
    const std::filesystem::path& output_dir) {
  namespace fs = std::filesystem;
  const fs::path geometry_stats_path = output_dir / "geometry_stats.csv";
  std::ofstream stats(geometry_stats_path);
  if (!stats) {
    throw std::runtime_error("no se pudo escribir: " + geometry_stats_path.string());
  }
  stats << "image_a,image_b,gap,matches,inliers,inlier_ratio,"
           "mean_reprojection_error_px,median_parallax_deg,valid\n";

  const CameraIntrinsics camera{config.fx, config.fy, config.cx, config.cy,
                                config.k1, config.k2, config.p1, config.p2,
                                config.k3};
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

}  // namespace scanner
