#include <iostream>
#include <stdexcept>
#include <string>

#include "scanner/config.hpp"
#include "scanner/pipeline.hpp"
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

    scanner::run_pipeline(config);
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Error: " << error.what() << '\n';
    return 1;
  }
}
