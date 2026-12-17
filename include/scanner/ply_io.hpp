#pragma once

#include <Eigen/Core>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace scanner {

struct ColoredPoint {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  std::array<std::uint8_t, 3> color = {255, 255, 255};
};

void write_ply(const std::string& path, const std::vector<ColoredPoint>& points);

}  // namespace scanner
