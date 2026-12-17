#include "scanner/pipeline.hpp"

#include <chrono>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "scanner/image_io.hpp"
#include "scanner/stage_bundle_adjustment.hpp"
#include "scanner/stage_export.hpp"
#include "scanner/stage_features.hpp"
#include "scanner/stage_geometry.hpp"
#include "scanner/stage_matching.hpp"
#include "scanner/stage_sfm.hpp"
#include "scanner/version.hpp"

namespace scanner {

void run_pipeline(const Config& config) {
  namespace fs = std::filesystem;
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
  std::cout << "SFM: min_parallax_deg=" << config.sfm_min_parallax_deg << '\n';
  std::cout << "BA: huber_delta_px=" << config.ba_huber_delta_px
            << " max_iterations=" << config.ba_max_iterations << '\n';

  const FeatureStageResult feature_result = run_feature_stage(config, images, output_dir);
  MatchingStageResult matching_result =
      run_matching_stage(config, images, feature_result.feature_sets, output_dir);
  const GeometryStageResult geometry_result = run_geometry_stage(
      config,
      images,
      feature_result.feature_sets,
      matching_result.pair_results,
      output_dir);
  const SfmStageResult sfm_result = run_sfm_stage(
      config,
      images,
      feature_result.feature_sets,
      matching_result.pair_results,
      geometry_result,
      output_dir);
  const BundleAdjustmentStageResult ba_result = run_bundle_adjustment_stage(
      config,
      images,
      feature_result.feature_sets,
      sfm_result.reconstruction,
      output_dir);
  const ExportStageResult export_result = run_export_stage(
      config,
      images,
      feature_result.feature_sets,
      ba_result,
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
  std::cout << "\nResumen sfm:\n";
  std::cout << "  imagenes registradas: " << sfm_result.images_registered << '/'
            << sfm_result.total_images << '\n';
  std::cout << "  puntos 3D: " << sfm_result.points3d << '\n';
  std::cout << "  error medio reproyeccion: " << std::fixed << std::setprecision(3)
            << sfm_result.mean_reprojection_error_px << " px\n";
  std::cout << "  tiempo sfm: " << std::fixed << std::setprecision(1) << sfm_result.elapsed_ms
            << " ms\n";
  std::cout << "\nResumen bundle adjustment:\n";
  std::cout << "  valido: " << (ba_result.valid ? "si" : "no")
            << " | convergido: " << (ba_result.converged ? "si" : "no") << '\n';
  std::cout << "  iteraciones: " << ba_result.iterations << '\n';
  std::cout << "  imagenes: " << ba_result.images_registered
            << " | puntos 3D: " << ba_result.points3d << '\n';
  std::cout << "  error medio reproyeccion: " << std::fixed << std::setprecision(3)
            << ba_result.initial_mean_reprojection_error_px << " -> "
            << ba_result.final_mean_reprojection_error_px << " px\n";
  std::cout << "  tiempo ba: " << std::fixed << std::setprecision(1) << ba_result.elapsed_ms
            << " ms\n";
  std::cout << "\nResumen exportacion:\n";
  std::cout << "  puntos exportados: " << export_result.points_exported << '\n';
  std::cout << "  puntos con color: " << export_result.points_colored << '\n';
  std::cout << "  tiempo export: " << std::fixed << std::setprecision(1)
            << export_result.elapsed_ms << " ms\n";
  std::cout << "\nSalidas:\n";
  std::cout << "  features: " << (output_dir / "features_stats.csv").string() << '\n';
  std::cout << "  keypoints: " << (output_dir / "previews").string() << '\n';
  std::cout << "  matches: " << (output_dir / "matches_stats.csv").string() << '\n';
  std::cout << "  vistas de matches: " << (output_dir / "matches").string() << '\n';
  std::cout << "  geometria: " << (output_dir / "geometry_stats.csv").string() << '\n';
  std::cout << "  resumen geometria: " << (output_dir / "geometry_summary.json").string() << '\n';
  std::cout << "  sfm: " << (output_dir / "sfm_stats.csv").string() << '\n';
  std::cout << "  resumen sfm: " << (output_dir / "sfm_summary.json").string() << '\n';
  std::cout << "  ba historial: " << (output_dir / "ba_history.csv").string() << '\n';
  std::cout << "  ba camaras: " << (output_dir / "ba_cameras.csv").string() << '\n';
  std::cout << "  ba poses: " << (output_dir / "ba_poses.csv").string() << '\n';
  std::cout << "  ba observaciones: " << (output_dir / "ba_observations.csv").string() << '\n';
  std::cout << "  resumen ba: " << (output_dir / "ba_summary.json").string() << '\n';
  std::cout << "  nube: " << (output_dir / "cloud.ply").string() << '\n';
  std::cout << "  metricas: " << (output_dir / "metrics.json").string() << '\n';
  std::cout << "  tiempo total: " << total_wall_ms << " ms\n";
}

}  // namespace scanner
