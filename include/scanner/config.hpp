#pragma once

#include <string>

namespace scanner {

struct Config {
  std::string images_dir = "data/captures/video_captura/raw";
  std::string output_dir = "out/video_captura";
  std::string calibration_file;
  int image_width = 800;
  int image_height = 600;
  double fx = 600.0;
  double fy = 600.0;
  double cx = 400.0;
  double cy = 300.0;
  double k1 = 0.0;
  double k2 = 0.0;
  double k3 = 0.0;
  double p1 = 0.0;
  double p2 = 0.0;
  int max_features = 1200;
  double quality_level = 0.01;
  int min_distance = 10;
  int descriptor_radius = 16;
  int max_pair_gap = 3;
  double match_ratio = 0.75;
  double ransac_threshold_px = 2.0;
  int ransac_max_iterations = 600;
  double ransac_confidence = 0.999;
  double sfm_min_parallax_deg = 1.0;
  double ba_huber_delta_px = 2.0;
  int ba_max_iterations = 20;
};

Config load_config(const std::string& path);

}  // namespace scanner
