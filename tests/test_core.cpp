#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "scanner/config.hpp"
#include "scanner/features.hpp"
#include "scanner/matching.hpp"
#include "scanner/types.hpp"

namespace {

int failures = 0;

void check(bool condition, const std::string& name) {
  if (condition) {
    std::cout << "ok: " << name << '\n';
  } else {
    std::cerr << "FAIL: " << name << '\n';
    ++failures;
  }
}

void test_config() {
  namespace fs = std::filesystem;
  const fs::path temp_path = fs::temp_directory_path() / "scanner3d_test_config.json";
  {
    std::ofstream out(temp_path);
    out << "{\"fx\": 700.0, \"image_width\": 640, \"match_ratio\": 0.8}";
  }
  const scanner::Config config = scanner::load_config(temp_path.string());
  check(std::fabs(config.fx - 700.0) < 1.0e-9, "config lee fx");
  check(std::fabs(config.fy - 600.0) < 1.0e-9, "config conserva default fy");
  check(config.image_width == 640, "config lee image_width");
  check(config.image_height == 600, "config conserva default image_height");
  check(std::fabs(config.match_ratio - 0.8) < 1.0e-9, "config lee match_ratio");
  check(config.max_pair_gap == 3, "config conserva default max_pair_gap");

  bool invalid_ratio_threw = false;
  {
    std::ofstream out(temp_path);
    out << "{\"match_ratio\": 1.5}";
  }
  try {
    (void)scanner::load_config(temp_path.string());
  } catch (const std::exception&) {
    invalid_ratio_threw = true;
  }
  check(invalid_ratio_threw, "config rechaza match_ratio invalido");

  bool missing_file_threw = false;
  try {
    (void)scanner::load_config((temp_path.string() + ".missing"));
  } catch (const std::exception&) {
    missing_file_threw = true;
  }
  check(missing_file_threw, "config rechaza archivo inexistente");

  const fs::path calibration_path =
      fs::temp_directory_path() / "scanner3d_test_calibration.json";
  {
    std::ofstream out(calibration_path);
    out << "{\"image_width\": 640, \"image_height\": 480, \"fx\": 700.0, "
           "\"fy\": 710.0, \"cx\": 315.0, \"cy\": 235.0, \"k1\": -0.1, "
           "\"k2\": 0.02, \"p1\": 0.001, \"p2\": -0.002, \"k3\": 0.003}";
  }
  const fs::path calibrated_config_path =
      fs::temp_directory_path() / "scanner3d_test_calibrated_config.json";
  {
    std::ofstream out(calibrated_config_path);
    out << "{\"calibration_file\": \"" << calibration_path.string()
        << "\", \"fx\": 500.0, \"image_width\": 800}";
  }
  const scanner::Config calibrated = scanner::load_config(calibrated_config_path.string());
  check(calibrated.image_width == 640 && calibrated.image_height == 480,
        "config usa dimensiones de calibracion");
  check(std::fabs(calibrated.fx - 700.0) < 1.0e-9 &&
            std::fabs(calibrated.fy - 710.0) < 1.0e-9 &&
            std::fabs(calibrated.cx - 315.0) < 1.0e-9 &&
            std::fabs(calibrated.cy - 235.0) < 1.0e-9,
        "config usa intrinsicos de calibracion");
  check(std::fabs(calibrated.k1 + 0.1) < 1.0e-9 &&
            std::fabs(calibrated.k2 - 0.02) < 1.0e-9 &&
            std::fabs(calibrated.p1 - 0.001) < 1.0e-9 &&
            std::fabs(calibrated.p2 + 0.002) < 1.0e-9 &&
            std::fabs(calibrated.k3 - 0.003) < 1.0e-9,
        "config usa distorsion de calibracion");

  std::error_code error;
  fs::remove(temp_path, error);
  fs::remove(calibration_path, error);
  fs::remove(calibrated_config_path, error);
}

scanner::GrayImage make_synthetic_image(int width, int height) {
  scanner::GrayImage image;
  image.width = width;
  image.height = height;
  image.pixels.resize(static_cast<std::size_t>(width * height));
  std::uint32_t state = 123456789u;
  for (std::uint8_t& pixel : image.pixels) {
    state = state * 1664525u + 1013904223u;
    pixel = static_cast<std::uint8_t>((state >> 24) & 0xFFu);
  }
  return image;
}

void test_features() {
  scanner::Config config;
  config.image_width = 160;
  config.image_height = 120;
  config.max_features = 50;
  config.quality_level = 0.005;
  config.min_distance = 10;
  config.descriptor_radius = 12;

  const scanner::GrayImage image = make_synthetic_image(160, 120);
  const scanner::FeatureSet features = scanner::detect_features(image, config);
  check(features.width == 160 && features.height == 120, "features conserva dimensiones");
  check(!features.keypoints.empty(), "features detecta keypoints");
  check(features.keypoints.size() <= 50, "features respeta max_features");

  bool bounds_ok = true;
  bool norm_ok = true;
  bool angle_ok = true;
  for (const scanner::Keypoint& keypoint : features.keypoints) {
    if (keypoint.x < 0.0f || keypoint.x >= static_cast<float>(image.width) ||
        keypoint.y < 0.0f || keypoint.y >= static_cast<float>(image.height)) {
      bounds_ok = false;
    }
    float norm = 0.0f;
    for (float value : keypoint.descriptor) {
      norm += value * value;
    }
    if (std::fabs(std::sqrt(norm) - 1.0f) > 1.0e-3f) {
      norm_ok = false;
    }
    if (keypoint.angle < 0.0f || keypoint.angle >= 6.2831855f) {
      angle_ok = false;
    }
  }
  check(bounds_ok, "keypoints dentro de la imagen");
  check(norm_ok, "descriptores normalizados");
  check(angle_ok, "angulos en rango [0, 2pi)");
}

scanner::FeatureSet make_feature_set(const std::vector<int>& xs, int y) {
  scanner::FeatureSet set;
  set.width = 200;
  set.height = 150;
  for (std::size_t i = 0; i < xs.size(); ++i) {
    scanner::Keypoint keypoint;
    keypoint.x = static_cast<float>(xs[i]);
    keypoint.y = static_cast<float>(y);
    keypoint.response = 1.0f;
    keypoint.angle = 0.0f;
    keypoint.descriptor.fill(0.0f);
    keypoint.descriptor[i * 7] = 1.0f;
    set.keypoints.push_back(keypoint);
  }
  return set;
}

void test_matching() {
  const scanner::FeatureSet query = make_feature_set({10, 30, 50, 70}, 20);
  const scanner::FeatureSet train = make_feature_set({15, 35, 55, 75}, 25);
  const std::vector<scanner::Match> matches = scanner::match_features(query, train, 0.75);
  check(matches.size() == query.keypoints.size(), "matching recupera correspondencias exactas");
  bool mapping_ok = true;
  bool distance_ok = true;
  for (const scanner::Match& match : matches) {
    if (match.query_index != match.train_index) {
      mapping_ok = false;
    }
    if (match.distance > 1.0e-4f) {
      distance_ok = false;
    }
  }
  check(mapping_ok, "matching conserva indices");
  check(distance_ok, "matching da distancia cercana a cero");

  std::vector<scanner::FeatureSet> sets(4);
  for (scanner::FeatureSet& set : sets) {
    set.width = 100;
    set.height = 100;
  }
  const std::vector<scanner::PairMatchResult> pairs = scanner::match_image_pairs(sets, 1, 0.75);
  check(pairs.size() == 4, "matching circular genera pares con gap 1");
  bool gap_ok = true;
  for (const scanner::PairMatchResult& pair : pairs) {
    if (pair.gap != 1) {
      gap_ok = false;
    }
  }
  check(gap_ok, "matching circular asigna gap correcto");
}

}  // namespace

int main() {
  try {
    test_config();
    test_features();
    test_matching();
  } catch (const std::exception& error) {
    std::cerr << "Excepcion no esperada: " << error.what() << '\n';
    return 1;
  }
  if (failures != 0) {
    std::cerr << failures << " pruebas fallaron\n";
    return 1;
  }
  std::cout << "Todas las pruebas pasaron\n";
  return 0;
}
