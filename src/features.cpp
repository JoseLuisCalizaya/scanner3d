#include "scanner/features.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace scanner {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 6.28318530717958647692f;
constexpr int kDescriptorGrid = 4;
constexpr int kOrientationBins = 8;

struct FloatImage {
  int width = 0;
  int height = 0;
  std::vector<float> data;
};

std::vector<float> gaussian_kernel(double sigma, int& radius) {
  radius = std::max(1, static_cast<int>(std::ceil(3.0 * sigma)));
  std::vector<float> kernel(static_cast<std::size_t>(2 * radius + 1));
  double sum = 0.0;
  for (int i = -radius; i <= radius; ++i) {
    const double value = std::exp(-(static_cast<double>(i) * i) / (2.0 * sigma * sigma));
    kernel[static_cast<std::size_t>(i + radius)] = static_cast<float>(value);
    sum += value;
  }
  for (float& value : kernel) {
    value = static_cast<float>(value / sum);
  }
  return kernel;
}

FloatImage gaussian_blur(const FloatImage& source, double sigma) {
  int radius = 1;
  const std::vector<float> kernel = gaussian_kernel(sigma, radius);
  const int width = source.width;
  const int height = source.height;
  FloatImage horizontal;
  horizontal.width = width;
  horizontal.height = height;
  horizontal.data.resize(source.data.size(), 0.0f);

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      float sum = 0.0f;
      for (int k = -radius; k <= radius; ++k) {
        const int sx = std::clamp(x + k, 0, width - 1);
        sum += source.data[static_cast<std::size_t>(y * width + sx)] *
               kernel[static_cast<std::size_t>(k + radius)];
      }
      horizontal.data[static_cast<std::size_t>(y * width + x)] = sum;
    }
  }

  FloatImage result;
  result.width = width;
  result.height = height;
  result.data.resize(source.data.size(), 0.0f);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      float sum = 0.0f;
      for (int k = -radius; k <= radius; ++k) {
        const int sy = std::clamp(y + k, 0, height - 1);
        sum += horizontal.data[static_cast<std::size_t>(sy * width + x)] *
               kernel[static_cast<std::size_t>(k + radius)];
      }
      result.data[static_cast<std::size_t>(y * width + x)] = sum;
    }
  }
  return result;
}

FloatImage to_float(const GrayImage& image) {
  FloatImage result;
  result.width = image.width;
  result.height = image.height;
  result.data.resize(image.pixels.size());
  for (std::size_t i = 0; i < image.pixels.size(); ++i) {
    result.data[i] = static_cast<float>(image.pixels[i]);
  }
  return result;
}

void compute_gradients(
    const FloatImage& image,
    std::vector<float>& gx,
    std::vector<float>& gy) {
  const int width = image.width;
  const int height = image.height;
  gx.assign(image.data.size(), 0.0f);
  gy.assign(image.data.size(), 0.0f);
  for (int y = 1; y < height - 1; ++y) {
    for (int x = 1; x < width - 1; ++x) {
      const std::size_t index = static_cast<std::size_t>(y * width + x);
      gx[index] = 0.5f * (image.data[index + 1] - image.data[index - 1]);
      gy[index] =
          0.5f * (image.data[index + static_cast<std::size_t>(width)] -
                  image.data[index - static_cast<std::size_t>(width)]);
    }
  }
}

float dominant_orientation(
    int ix,
    int iy,
    int radius,
    int width,
    int height,
    const std::vector<float>& gx,
    const std::vector<float>& gy) {
  constexpr int kBins = 36;
  std::array<float, kBins> histogram{};
  const float sigma = 0.5f * static_cast<float>(radius);
  const float sigma2 = 2.0f * sigma * sigma;
  const float radius2 = static_cast<float>(radius * radius);

  for (int dy = -radius; dy <= radius; ++dy) {
    const int y = iy + dy;
    if (y < 0 || y >= height) {
      continue;
    }
    for (int dx = -radius; dx <= radius; ++dx) {
      const int x = ix + dx;
      if (x < 0 || x >= width) {
        continue;
      }
      const float dist2 = static_cast<float>(dx * dx + dy * dy);
      if (dist2 > radius2) {
        continue;
      }
      const std::size_t index = static_cast<std::size_t>(y * width + x);
      const float gxv = gx[index];
      const float gyv = gy[index];
      const float magnitude = std::sqrt(gxv * gxv + gyv * gyv);
      if (magnitude < 1.0e-6f) {
        continue;
      }
      float angle = std::atan2(gyv, gxv);
      if (angle < 0.0f) {
        angle += kTwoPi;
      }
      const int bin = std::min(kBins - 1, static_cast<int>(angle * kBins / kTwoPi));
      const float weight = magnitude * std::exp(-dist2 / sigma2);
      histogram[static_cast<std::size_t>(bin)] += weight;
    }
  }

  std::array<float, kBins> smoothed{};
  for (int i = 0; i < kBins; ++i) {
    const float prev = histogram[static_cast<std::size_t>((i + kBins - 1) % kBins)];
    const float next = histogram[static_cast<std::size_t>((i + 1) % kBins)];
    smoothed[static_cast<std::size_t>(i)] = 0.25f * prev + 0.5f * histogram[static_cast<std::size_t>(i)] + 0.25f * next;
  }
  const auto peak_it = std::max_element(smoothed.begin(), smoothed.end());
  if (*peak_it <= 0.0f) {
    return 0.0f;
  }
  const int peak = static_cast<int>(peak_it - smoothed.begin());
  return (static_cast<float>(peak) + 0.5f) * kTwoPi / static_cast<float>(kBins);
}

bool build_descriptor(
    int ix,
    int iy,
    float angle,
    int radius,
    int width,
    int height,
    const std::vector<float>& gx,
    const std::vector<float>& gy,
    std::array<float, kDescriptorSize>& descriptor) {
  descriptor.fill(0.0f);
  const float r = static_cast<float>(radius);
  const float bin_size = 2.0f * r / static_cast<float>(kDescriptorGrid);
  const float sigma = 0.5f * r;
  const float sigma2 = 2.0f * sigma * sigma;
  const float cos_angle = std::cos(angle);
  const float sin_angle = std::sin(angle);

  for (int dy = -radius; dy <= radius; ++dy) {
    const int y = iy + dy;
    if (y < 0 || y >= height) {
      continue;
    }
    for (int dx = -radius; dx <= radius; ++dx) {
      const int x = ix + dx;
      if (x < 0 || x >= width) {
        continue;
      }
      const std::size_t index = static_cast<std::size_t>(y * width + x);
      const float gxv = gx[index];
      const float gyv = gy[index];
      const float magnitude = std::sqrt(gxv * gxv + gyv * gyv);
      if (magnitude < 1.0e-6f) {
        continue;
      }

      const float u = static_cast<float>(dx) * cos_angle + static_cast<float>(dy) * sin_angle;
      const float v = -static_cast<float>(dx) * sin_angle + static_cast<float>(dy) * cos_angle;
      if (u < -r || u > r || v < -r || v > r) {
        continue;
      }

      const float fu = std::min(
          static_cast<float>(kDescriptorGrid) - 1.0e-4f,
          std::max(0.0f, (u + r) / bin_size));
      const float fv = std::min(
          static_cast<float>(kDescriptorGrid) - 1.0e-4f,
          std::max(0.0f, (v + r) / bin_size));
      const int su = static_cast<int>(fu);
      const int sv = static_cast<int>(fv);
      const float du = fu - static_cast<float>(su);
      const float dv = fv - static_cast<float>(sv);

      float relative_angle = std::atan2(gyv, gxv) - angle;
      while (relative_angle < 0.0f) {
        relative_angle += kTwoPi;
      }
      while (relative_angle >= kTwoPi) {
        relative_angle -= kTwoPi;
      }
      const float fo = relative_angle * static_cast<float>(kOrientationBins) / kTwoPi;
      const float fo_floor = std::floor(fo);
      const int so = static_cast<int>(fo_floor) % kOrientationBins;
      const float d_o = fo - fo_floor;

      const float gaussian = std::exp(-(u * u + v * v) / sigma2);
      const float weight = magnitude * gaussian;
      const float wu[2] = {1.0f - du, du};
      const float wv[2] = {1.0f - dv, dv};
      const float wo[2] = {1.0f - d_o, d_o};
      const int su_idx[2] = {su, std::min(kDescriptorGrid - 1, su + 1)};
      const int sv_idx[2] = {sv, std::min(kDescriptorGrid - 1, sv + 1)};
      const int so_idx[2] = {so, (so + 1) % kOrientationBins};

      for (int a = 0; a < 2; ++a) {
        for (int b = 0; b < 2; ++b) {
          for (int c = 0; c < 2; ++c) {
            const float w = weight * wu[a] * wv[b] * wo[c];
            const int hist_index =
                ((su_idx[a] * kDescriptorGrid + sv_idx[b]) * kOrientationBins) + so_idx[c];
            descriptor[static_cast<std::size_t>(hist_index)] += w;
          }
        }
      }
    }
  }

  float norm = 0.0f;
  for (float value : descriptor) {
    norm += value * value;
  }
  norm = std::sqrt(norm);
  if (norm < 1.0e-8f) {
    return false;
  }
  for (float& value : descriptor) {
    value = std::min(value / norm, 0.2f);
  }
  norm = 0.0f;
  for (float value : descriptor) {
    norm += value * value;
  }
  norm = std::sqrt(norm);
  if (norm < 1.0e-8f) {
    return false;
  }
  for (float& value : descriptor) {
    value /= norm;
  }
  return true;
}

struct Candidate {
  int x = 0;
  int y = 0;
  float response = 0.0f;
};

long long cell_key(int cx, int cy) {
  return (static_cast<long long>(cx) << 32) ^ static_cast<unsigned int>(cy);
}

}  // namespace

FeatureSet detect_features(const GrayImage& image, const Config& config) {
  if (image.empty()) {
    throw std::runtime_error("imagen vacia para detectar caracteristicas");
  }
  const int width = image.width;
  const int height = image.height;
  const int descriptor_radius = config.descriptor_radius;
  const int margin = std::max(descriptor_radius + 2, config.min_distance);

  FloatImage gray = to_float(image);
  FloatImage smooth = gaussian_blur(gray, 1.0);
  std::vector<float> gx;
  std::vector<float> gy;
  compute_gradients(smooth, gx, gy);

  const std::size_t count = static_cast<std::size_t>(width * height);
  FloatImage ixx;
  FloatImage iyy;
  FloatImage ixy;
  ixx.width = iyy.width = ixy.width = width;
  ixx.height = iyy.height = ixy.height = height;
  ixx.data.resize(count);
  iyy.data.resize(count);
  ixy.data.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    ixx.data[i] = gx[i] * gx[i];
    iyy.data[i] = gy[i] * gy[i];
    ixy.data[i] = gx[i] * gy[i];
  }
  const FloatImage sxx = gaussian_blur(ixx, 1.5);
  const FloatImage syy = gaussian_blur(iyy, 1.5);
  const FloatImage sxy = gaussian_blur(ixy, 1.5);

  std::vector<float> response(count, 0.0f);
  float max_response = 0.0f;
  if (width > 2 * margin + 2 && height > 2 * margin + 2) {
    for (int y = margin; y < height - margin; ++y) {
      for (int x = margin; x < width - margin; ++x) {
        const std::size_t i = static_cast<std::size_t>(y * width + x);
        const float a = sxx.data[i];
        const float b = sxy.data[i];
        const float c = syy.data[i];
        const float half = 0.5f * (a + c);
        const float delta = std::sqrt(std::max(0.0f, 0.25f * (a - c) * (a - c) + b * b));
        const float lambda_min = half - delta;
        response[i] = lambda_min;
        if (lambda_min > max_response) {
          max_response = lambda_min;
        }
      }
    }
  }
  FeatureSet result;
  result.width = width;
  result.height = height;
  if (max_response <= 0.0f) {
    return result;
  }

  const float threshold = static_cast<float>(config.quality_level) * max_response;
  constexpr int kNmsRadius = 2;
  std::vector<Candidate> candidates;
  for (int y = margin; y < height - margin; ++y) {
    for (int x = margin; x < width - margin; ++x) {
      const std::size_t i = static_cast<std::size_t>(y * width + x);
      const float value = response[i];
      if (value < threshold) {
        continue;
      }
      bool is_max = true;
      for (int dy = -kNmsRadius; dy <= kNmsRadius && is_max; ++dy) {
        for (int dx = -kNmsRadius; dx <= kNmsRadius; ++dx) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const std::size_t j = static_cast<std::size_t>((y + dy) * width + (x + dx));
          if (response[j] > value) {
            is_max = false;
            break;
          }
        }
      }
      if (is_max) {
        candidates.push_back({x, y, value});
      }
    }
  }
  std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
    return a.response > b.response;
  });

  const int cell = std::max(1, config.min_distance);
  const float min_distance2 = static_cast<float>(config.min_distance * config.min_distance);
  std::unordered_map<long long, std::vector<int>> grid;
  result.keypoints.reserve(static_cast<std::size_t>(config.max_features));

  for (const Candidate& candidate : candidates) {
    if (static_cast<int>(result.keypoints.size()) >= config.max_features) {
      break;
    }
    const int cx = candidate.x / cell;
    const int cy = candidate.y / cell;
    bool too_close = false;
    for (int oy = -1; oy <= 1 && !too_close; ++oy) {
      for (int ox = -1; ox <= 1 && !too_close; ++ox) {
        const auto it = grid.find(cell_key(cx + ox, cy + oy));
        if (it == grid.end()) {
          continue;
        }
        for (const int other_index : it->second) {
          const Keypoint& other = result.keypoints[static_cast<std::size_t>(other_index)];
          const float dx = static_cast<float>(candidate.x) - other.x;
          const float dy = static_cast<float>(candidate.y) - other.y;
          if (dx * dx + dy * dy < min_distance2) {
            too_close = true;
            break;
          }
        }
      }
    }
    if (too_close) {
      continue;
    }

    const float angle = dominant_orientation(
        candidate.x, candidate.y, descriptor_radius, width, height, gx, gy);
    Keypoint keypoint;
    if (!build_descriptor(
            candidate.x,
            candidate.y,
            angle,
            descriptor_radius,
            width,
            height,
            gx,
            gy,
            keypoint.descriptor)) {
      continue;
    }
    keypoint.x = static_cast<float>(candidate.x);
    keypoint.y = static_cast<float>(candidate.y);
    keypoint.response = candidate.response;
    keypoint.angle = angle;
    const int new_index = static_cast<int>(result.keypoints.size());
    result.keypoints.push_back(keypoint);
    grid[cell_key(cx, cy)].push_back(new_index);
  }
  return result;
}

void save_keypoint_preview(
    const std::string& image_path,
    const FeatureSet& features,
    const std::string& output_path) {
  cv::Mat image = cv::imread(image_path, cv::IMREAD_COLOR);
  if (image.empty()) {
    throw std::runtime_error("no se pudo leer la imagen para vista previa: " + image_path);
  }
  for (const Keypoint& keypoint : features.keypoints) {
    const cv::Point center(
        static_cast<int>(std::lround(keypoint.x)),
        static_cast<int>(std::lround(keypoint.y)));
    cv::circle(image, center, 3, cv::Scalar(0, 200, 255), 1, cv::LINE_AA);
    const cv::Point tip(
        static_cast<int>(std::lround(keypoint.x + 12.0f * std::cos(keypoint.angle))),
        static_cast<int>(std::lround(keypoint.y + 12.0f * std::sin(keypoint.angle))));
    cv::line(image, center, tip, cv::Scalar(255, 180, 0), 1, cv::LINE_AA);
  }
  const std::string label = "keypoints: " + std::to_string(features.keypoints.size());
  cv::putText(image, label, cv::Point(12, 28), cv::FONT_HERSHEY_SIMPLEX, 0.75,
              cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
  cv::putText(image, label, cv::Point(12, 28), cv::FONT_HERSHEY_SIMPLEX, 0.75,
              cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
  if (!cv::imwrite(output_path, image)) {
    throw std::runtime_error("no se pudo escribir vista previa: " + output_path);
  }
}

}  // namespace scanner
