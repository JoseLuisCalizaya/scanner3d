#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include "scanner/config.hpp"
#include "scanner/features.hpp"
#include "scanner/image_io.hpp"
#include "scanner/types.hpp"
#include "scanner/version.hpp"

namespace {

struct Args {
  std::string config_path = "config/video_captura.json";
  std::string images_dir;
  std::string output_dir;
  int max_features = 0;
  bool help = false;
  bool version = false;
};

void print_usage() {
  std::cout << "Uso: scanner3d [--config archivo] [--images carpeta] [--out carpeta]\n"
            << "                [--max-features N] [--version] [--help]\n";
}

Args parse_args(int argc, char** argv) {
  Args args;
  for (int i = 1; i < argc; ++i) {
    const std::string option = argv[i];
    const auto next_value = [&]() -> std::string {
      if (i + 1 >= argc) {
        throw std::runtime_error("falta valor para " + option);
      }
      return argv[++i];
    };
    if (option == "--help" || option == "-h") {
      args.help = true;
    } else if (option == "--version") {
      args.version = true;
    } else if (option == "--config") {
      args.config_path = next_value();
    } else if (option == "--images") {
      args.images_dir = next_value();
    } else if (option == "--out") {
      args.output_dir = next_value();
    } else if (option == "--max-features") {
      args.max_features = std::stoi(next_value());
    } else {
      throw std::runtime_error("opcion desconocida: " + option);
    }
  }
  return args;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Args args = parse_args(argc, argv);
    if (args.help) {
      print_usage();
      return 0;
    }
    if (args.version) {
      std::cout << "scanner3d " << scanner::kVersionMajor << '.'
                << scanner::kVersionMinor << '.' << scanner::kVersionPatch << '\n';
      return 0;
    }

    scanner::Config config = scanner::load_config(args.config_path);
    if (!args.images_dir.empty()) {
      config.images_dir = args.images_dir;
    }
    if (!args.output_dir.empty()) {
      config.output_dir = args.output_dir;
    }
    if (args.max_features > 0) {
      config.max_features = args.max_features;
    }

    const std::vector<std::string> images = scanner::list_images(config.images_dir);
    namespace fs = std::filesystem;
    const fs::path output_dir(config.output_dir);
    const fs::path preview_dir = output_dir / "previews";
    fs::create_directories(preview_dir);

    const fs::path stats_path = output_dir / "features_stats.csv";
    std::ofstream stats(stats_path);
    if (!stats) {
      throw std::runtime_error("no se pudo escribir: " + stats_path.string());
    }
    stats << "image,width,height,keypoints,time_ms\n";

    std::cout << "scanner3d " << scanner::kVersionMajor << '.' << scanner::kVersionMinor
              << '.' << scanner::kVersionPatch << '\n';
    std::cout << "Imagenes: " << images.size() << " en " << config.images_dir << '\n';
    std::cout << "Camara: fx=" << config.fx << " fy=" << config.fy << " cx=" << config.cx
              << " cy=" << config.cy << " k1=" << config.k1 << " k2=" << config.k2 << '\n';
    std::cout << "Features: max=" << config.max_features << " quality=" << config.quality_level
              << " min_distance=" << config.min_distance
              << " descriptor_radius=" << config.descriptor_radius << '\n';

    const auto total_start = std::chrono::steady_clock::now();
    std::size_t total_keypoints = 0;
    std::size_t min_keypoints = std::numeric_limits<std::size_t>::max();
    std::size_t max_keypoints = 0;
    double total_ms = 0.0;

    for (std::size_t i = 0; i < images.size(); ++i) {
      const std::string& image_path = images[i];
      const auto start = std::chrono::steady_clock::now();
      const scanner::GrayImage gray = scanner::load_gray_image(image_path);
      if (gray.width != config.image_width || gray.height != config.image_height) {
        throw std::runtime_error(
            image_path + ": tamano " + std::to_string(gray.width) + "x" +
            std::to_string(gray.height) + " no coincide con config " +
            std::to_string(config.image_width) + "x" + std::to_string(config.image_height));
      }
      const scanner::FeatureSet features = scanner::detect_features(gray, config);
      const auto elapsed = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - start);
      const double ms = elapsed.count();
      total_ms += ms;

      const fs::path source_path(image_path);
      const fs::path preview_path = preview_dir / ("keypoints_" + source_path.stem().string() + ".png");
      scanner::save_keypoint_preview(image_path, features, preview_path.string());

      const std::size_t count = features.keypoints.size();
      total_keypoints += count;
      min_keypoints = std::min(min_keypoints, count);
      max_keypoints = std::max(max_keypoints, count);
      stats << source_path.filename().string() << ',' << features.width << ',' << features.height
            << ',' << count << ',' << std::fixed << std::setprecision(2) << ms << '\n';

      std::cout << '[' << std::setw(2) << (i + 1) << '/' << images.size() << "] "
                << std::left << std::setw(14) << source_path.filename().string() << std::right
                << " keypoints=" << count << " time=" << std::fixed << std::setprecision(1)
                << ms << "ms\n";
    }

    const double total_wall_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - total_start).count();
    std::cout << "\nResumen features:\n";
    std::cout << "  imagenes: " << images.size() << '\n';
    std::cout << "  keypoints totales: " << total_keypoints << '\n';
    std::cout << "  keypoints promedio: "
              << (images.empty() ? 0.0 : static_cast<double>(total_keypoints) / images.size()) << '\n';
    std::cout << "  keypoints min/max: " << min_keypoints << '/' << max_keypoints << '\n';
    std::cout << "  tiempo deteccion: " << std::fixed << std::setprecision(1) << total_ms << " ms\n";
    std::cout << "  tiempo total: " << total_wall_ms << " ms\n";
    std::cout << "  stats: " << stats_path.string() << '\n';
    std::cout << "  previews: " << preview_dir.string() << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Error: " << error.what() << '\n';
    return 1;
  }
}
