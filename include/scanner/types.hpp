#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace scanner {

constexpr int kDescriptorSize = 128;

struct Keypoint {
  float x = 0.0f;
  float y = 0.0f;
  float response = 0.0f;
  float angle = 0.0f;
  std::array<float, kDescriptorSize> descriptor{};
};

struct FeatureSet {
  int width = 0;
  int height = 0;
  std::vector<Keypoint> keypoints;
};

struct GrayImage {
  int width = 0;
  int height = 0;
  std::vector<std::uint8_t> pixels;

  bool empty() const { return width <= 0 || height <= 0 || pixels.empty(); }
};

}  // namespace scanner
