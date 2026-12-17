#include "scanner/config.hpp"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace scanner {
namespace {

struct JsonValue {
  bool is_number = false;
  double number = 0.0;
  std::string text;
};

class Reader {
 public:
  explicit Reader(std::string text) : text_(std::move(text)) {}

  std::map<std::string, JsonValue> parse_object() {
    std::map<std::string, JsonValue> values;
    skip_ws();
    expect('{');
    skip_ws();
    if (peek() == '}') {
      ++pos_;
      skip_ws();
      if (pos_ != text_.size()) {
        fail("contenido extra despues del objeto");
      }
      return values;
    }
    while (true) {
      skip_ws();
      const std::string key = parse_string();
      skip_ws();
      expect(':');
      skip_ws();
      JsonValue value;
      if (peek() == '"') {
        value.text = parse_string();
      } else {
        value.is_number = true;
        value.number = parse_number();
      }
      values[key] = std::move(value);
      skip_ws();
      const char sep = get();
      if (sep == '}') {
        break;
      }
      if (sep != ',') {
        fail("se esperaba ',' o '}'");
      }
    }
    skip_ws();
    if (pos_ != text_.size()) {
      fail("contenido extra despues del objeto");
    }
    return values;
  }

 private:
  std::string text_;
  std::size_t pos_ = 0;

  [[noreturn]] void fail(const std::string& message) const {
    throw std::runtime_error("JSON en posicion " + std::to_string(pos_) + ": " + message);
  }

  void skip_ws() {
    while (pos_ < text_.size() &&
           std::isspace(static_cast<unsigned char>(text_[pos_])) != 0) {
      ++pos_;
    }
  }

  char peek() const {
    if (pos_ >= text_.size()) {
      fail("fin inesperado");
    }
    return text_[pos_];
  }

  char get() {
    const char value = peek();
    ++pos_;
    return value;
  }

  void expect(char expected) {
    const char actual = get();
    if (actual != expected) {
      fail(std::string("se esperaba '") + expected + "'");
    }
  }

  std::string parse_string() {
    expect('"');
    std::string out;
    while (pos_ < text_.size()) {
      const char c = get();
      if (c == '"') {
        return out;
      }
      if (c != '\\') {
        out.push_back(c);
        continue;
      }
      const char esc = get();
      switch (esc) {
        case '"':
        case '\\':
        case '/':
          out.push_back(esc);
          break;
        case 'n':
          out.push_back('\n');
          break;
        case 't':
          out.push_back('\t');
          break;
        case 'r':
          out.push_back('\r');
          break;
        default:
          fail("escape no soportado");
      }
    }
    fail("cadena sin cerrar");
  }

  double parse_number() {
    const std::size_t start = pos_;
    if (peek() == '-' || peek() == '+') {
      ++pos_;
    }
    bool has_digits = false;
    while (pos_ < text_.size() &&
           std::isdigit(static_cast<unsigned char>(text_[pos_])) != 0) {
      has_digits = true;
      ++pos_;
    }
    if (pos_ < text_.size() && text_[pos_] == '.') {
      ++pos_;
      while (pos_ < text_.size() &&
             std::isdigit(static_cast<unsigned char>(text_[pos_])) != 0) {
        has_digits = true;
        ++pos_;
      }
    }
    if (!has_digits) {
      fail("numero invalido");
    }
    if (pos_ < text_.size() && (text_[pos_] == 'e' || text_[pos_] == 'E')) {
      ++pos_;
      if (pos_ < text_.size() && (text_[pos_] == '-' || text_[pos_] == '+')) {
        ++pos_;
      }
      bool has_exp = false;
      while (pos_ < text_.size() &&
             std::isdigit(static_cast<unsigned char>(text_[pos_])) != 0) {
        has_exp = true;
        ++pos_;
      }
      if (!has_exp) {
        fail("exponente invalido");
      }
    }
    return std::stod(text_.substr(start, pos_ - start));
  }
};

double number_or(
    const std::map<std::string, JsonValue>& values,
    const std::string& key,
    double fallback) {
  const auto it = values.find(key);
  if (it == values.end()) {
    return fallback;
  }
  if (!it->second.is_number) {
    throw std::runtime_error("config: '" + key + "' debe ser numero");
  }
  return it->second.number;
}

int int_or(
    const std::map<std::string, JsonValue>& values,
    const std::string& key,
    int fallback) {
  return static_cast<int>(std::llround(number_or(values, key, static_cast<double>(fallback))));
}

std::string string_or(
    const std::map<std::string, JsonValue>& values,
    const std::string& key,
    const std::string& fallback) {
  const auto it = values.find(key);
  if (it == values.end()) {
    return fallback;
  }
  if (it->second.is_number) {
    throw std::runtime_error("config: '" + key + "' debe ser texto");
  }
  return it->second.text;
}

}  // namespace

Config load_config(const std::string& path) {
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("no se pudo abrir config: " + path);
  }
  std::ostringstream buffer;
  buffer << input.rdbuf();
  Reader reader(buffer.str());
  const auto values = reader.parse_object();

  Config config;
  config.images_dir = string_or(values, "images_dir", config.images_dir);
  config.output_dir = string_or(values, "output_dir", config.output_dir);
  config.calibration_file =
      string_or(values, "calibration_file", config.calibration_file);
  config.image_width = int_or(values, "image_width", config.image_width);
  config.image_height = int_or(values, "image_height", config.image_height);
  config.fx = number_or(values, "fx", config.fx);
  config.fy = number_or(values, "fy", config.fy);
  config.cx = number_or(values, "cx", config.cx);
  config.cy = number_or(values, "cy", config.cy);
  config.k1 = number_or(values, "k1", config.k1);
  config.k2 = number_or(values, "k2", config.k2);
  config.k3 = number_or(values, "k3", config.k3);
  config.p1 = number_or(values, "p1", config.p1);
  config.p2 = number_or(values, "p2", config.p2);
  config.max_features = int_or(values, "max_features", config.max_features);
  config.quality_level = number_or(values, "quality_level", config.quality_level);
  config.min_distance = int_or(values, "min_distance", config.min_distance);
  config.descriptor_radius = int_or(values, "descriptor_radius", config.descriptor_radius);
  config.max_pair_gap = int_or(values, "max_pair_gap", config.max_pair_gap);
  config.match_ratio = number_or(values, "match_ratio", config.match_ratio);
  config.ransac_threshold_px =
      number_or(values, "ransac_threshold_px", config.ransac_threshold_px);
  config.ransac_max_iterations =
      int_or(values, "ransac_max_iterations", config.ransac_max_iterations);
  config.ransac_confidence =
      number_or(values, "ransac_confidence", config.ransac_confidence);
  config.sfm_min_parallax_deg =
      number_or(values, "sfm_min_parallax_deg", config.sfm_min_parallax_deg);
  config.ba_huber_delta_px =
      number_or(values, "ba_huber_delta_px", config.ba_huber_delta_px);
  config.ba_max_iterations =
      int_or(values, "ba_max_iterations", config.ba_max_iterations);

  if (!config.calibration_file.empty()) {
    std::ifstream calibration_input(config.calibration_file);
    if (!calibration_input) {
      throw std::runtime_error("no se pudo abrir calibracion: " + config.calibration_file);
    }
    std::ostringstream calibration_buffer;
    calibration_buffer << calibration_input.rdbuf();
    Reader calibration_reader(calibration_buffer.str());
    const auto calibration_values = calibration_reader.parse_object();
    config.image_width = int_or(calibration_values, "image_width", config.image_width);
    config.image_height = int_or(calibration_values, "image_height", config.image_height);
    config.fx = number_or(calibration_values, "fx", config.fx);
    config.fy = number_or(calibration_values, "fy", config.fy);
    config.cx = number_or(calibration_values, "cx", config.cx);
    config.cy = number_or(calibration_values, "cy", config.cy);
    config.k1 = number_or(calibration_values, "k1", config.k1);
    config.k2 = number_or(calibration_values, "k2", config.k2);
    config.k3 = number_or(calibration_values, "k3", config.k3);
    config.p1 = number_or(calibration_values, "p1", config.p1);
    config.p2 = number_or(calibration_values, "p2", config.p2);
  }

  if (config.image_width <= 0 || config.image_height <= 0) {
    throw std::runtime_error("config: dimensiones de imagen invalidas");
  }
  if (config.fx <= 0.0 || config.fy <= 0.0) {
    throw std::runtime_error("config: fx y fy deben ser > 0");
  }
  if (config.max_features <= 0) {
    throw std::runtime_error("config: max_features debe ser > 0");
  }
  if (config.quality_level <= 0.0) {
    throw std::runtime_error("config: quality_level debe ser > 0");
  }
  if (config.min_distance < 1) {
    throw std::runtime_error("config: min_distance debe ser >= 1");
  }
  if (config.descriptor_radius < 8) {
    throw std::runtime_error("config: descriptor_radius debe ser >= 8");
  }
  if (config.max_pair_gap < 1) {
    throw std::runtime_error("config: max_pair_gap debe ser >= 1");
  }
  if (!(config.match_ratio > 0.0 && config.match_ratio < 1.0)) {
    throw std::runtime_error("config: match_ratio debe estar entre 0 y 1");
  }
  if (config.ransac_threshold_px <= 0.0) {
    throw std::runtime_error("config: ransac_threshold_px debe ser > 0");
  }
  if (config.ransac_max_iterations < 1) {
    throw std::runtime_error("config: ransac_max_iterations debe ser >= 1");
  }
  if (!(config.ransac_confidence > 0.0 && config.ransac_confidence < 1.0)) {
    throw std::runtime_error("config: ransac_confidence debe estar entre 0 y 1");
  }
  if (config.sfm_min_parallax_deg <= 0.0) {
    throw std::runtime_error("config: sfm_min_parallax_deg debe ser > 0");
  }
  if (config.ba_huber_delta_px <= 0.0) {
    throw std::runtime_error("config: ba_huber_delta_px debe ser > 0");
  }
  if (config.ba_max_iterations < 1) {
    throw std::runtime_error("config: ba_max_iterations debe ser >= 1");
  }
  return config;
}

}  // namespace scanner
