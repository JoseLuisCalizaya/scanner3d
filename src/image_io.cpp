#include "scanner/image_io.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <stdexcept>

#include <opencv2/imgcodecs.hpp>

namespace scanner {
namespace {

bool has_image_extension(const std::filesystem::path& path) {
  std::string ext = path.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return ext == ".jpg" || ext == ".jpeg" || ext == ".png" || ext == ".bmp" ||
         ext == ".tif" || ext == ".tiff" || ext == ".webp";
}

}  // namespace

GrayImage load_gray_image(const std::string& path) {
  cv::Mat image = cv::imread(path, cv::IMREAD_GRAYSCALE);
  if (image.empty()) {
    throw std::runtime_error("no se pudo leer la imagen: " + path);
  }
  if (image.type() != CV_8UC1) {
    throw std::runtime_error("formato de imagen no soportado: " + path);
  }
  if (!image.isContinuous()) {
    image = image.clone();
  }
  GrayImage gray;
  gray.width = image.cols;
  gray.height = image.rows;
  gray.pixels.assign(image.data, image.data + image.total());
  return gray;
}

std::vector<std::string> list_images(const std::string& directory) {
  namespace fs = std::filesystem;
  std::error_code error;
  const fs::path dir_path(directory);
  if (!fs::is_directory(dir_path, error) || error) {
    throw std::runtime_error("carpeta de imagenes no encontrada: " + directory);
  }
  std::vector<fs::path> paths;
  for (const auto& entry : fs::directory_iterator(dir_path, error)) {
    if (error) {
      throw std::runtime_error("error leyendo carpeta: " + directory);
    }
    if (entry.is_regular_file() && has_image_extension(entry.path())) {
      paths.push_back(entry.path());
    }
  }
  if (paths.empty()) {
    throw std::runtime_error("no hay imagenes en: " + directory);
  }
  std::sort(paths.begin(), paths.end(), [](const fs::path& a, const fs::path& b) {
    return a.filename().string() < b.filename().string();
  });
  std::vector<std::string> result;
  result.reserve(paths.size());
  for (const auto& path : paths) {
    result.push_back(path.string());
  }
  return result;
}

}  // namespace scanner
