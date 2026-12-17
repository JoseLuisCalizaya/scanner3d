#pragma once

#include <string>

#include "scanner/config.hpp"
#include "scanner/types.hpp"

namespace scanner {

FeatureSet detect_features(const GrayImage& image, const Config& config);
void save_keypoint_preview(
    const std::string& image_path,
    const FeatureSet& features,
    const std::string& output_path);

}  // namespace scanner
