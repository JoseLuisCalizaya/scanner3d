#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "scanner/config.hpp"
#include "scanner/features.hpp"
#include "scanner/stage_bundle_adjustment.hpp"

namespace scanner {

struct ExportStageResult {
  bool valid = false;
  std::size_t points_exported = 0;
  std::size_t points_colored = 0;
  double elapsed_ms = 0.0;
};

ExportStageResult run_export_stage(
    const Config& config,
    const std::vector<std::string>& images,
    const std::vector<FeatureSet>& feature_sets,
    const BundleAdjustmentStageResult& ba_result,
    const std::filesystem::path& output_dir);

}  // namespace scanner
