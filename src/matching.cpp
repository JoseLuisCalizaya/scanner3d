#include "scanner/matching.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace scanner {
namespace {

float descriptor_distance_squared(
    const std::array<float, kDescriptorSize>& a,
    const std::array<float, kDescriptorSize>& b) {
  float dot = 0.0f;
  for (int i = 0; i < kDescriptorSize; ++i) {
    dot += a[static_cast<std::size_t>(i)] * b[static_cast<std::size_t>(i)];
  }
  return std::max(0.0f, 2.0f - 2.0f * dot);
}

}  // namespace

std::vector<Match> match_features(
    const FeatureSet& query,
    const FeatureSet& train,
    double ratio) {
  std::vector<Match> matches;
  const int query_count = static_cast<int>(query.keypoints.size());
  const int train_count = static_cast<int>(train.keypoints.size());
  if (query_count == 0 || train_count < 2) {
    return matches;
  }

  const float ratio_squared = static_cast<float>(ratio * ratio);
  const float infinity = std::numeric_limits<float>::infinity();

  std::vector<float> best_query(query_count, infinity);
  std::vector<float> second_query(query_count, infinity);
  std::vector<int> best_train_for_query(query_count, -1);
  std::vector<float> best_query_for_train(train_count, infinity);
  std::vector<int> best_query_index_for_train(train_count, -1);

  for (int i = 0; i < query_count; ++i) {
    const auto& descriptor = query.keypoints[static_cast<std::size_t>(i)].descriptor;
    float best = infinity;
    float second = infinity;
    int best_j = -1;
    for (int j = 0; j < train_count; ++j) {
      const float distance = descriptor_distance_squared(
          descriptor, train.keypoints[static_cast<std::size_t>(j)].descriptor);
      if (distance < best) {
        second = best;
        best = distance;
        best_j = j;
      } else if (distance < second) {
        second = distance;
      }
      if (distance < best_query_for_train[static_cast<std::size_t>(j)]) {
        best_query_for_train[static_cast<std::size_t>(j)] = distance;
        best_query_index_for_train[static_cast<std::size_t>(j)] = i;
      }
    }
    best_query[static_cast<std::size_t>(i)] = best;
    second_query[static_cast<std::size_t>(i)] = second;
    best_train_for_query[static_cast<std::size_t>(i)] = best_j;
  }

  for (int i = 0; i < query_count; ++i) {
    const int best_j = best_train_for_query[static_cast<std::size_t>(i)];
    if (best_j < 0) {
      continue;
    }
    const float best = best_query[static_cast<std::size_t>(i)];
    const float second = second_query[static_cast<std::size_t>(i)];
    if (!(second > 1.0e-12f) || !(best < ratio_squared * second)) {
      continue;
    }
    if (best_query_index_for_train[static_cast<std::size_t>(best_j)] != i) {
      continue;
    }
    Match match;
    match.query_index = i;
    match.train_index = best_j;
    match.distance = std::sqrt(best);
    matches.push_back(match);
  }
  return matches;
}

std::vector<PairMatchResult> match_image_pairs(
    const std::vector<FeatureSet>& features,
    int max_pair_gap,
    double ratio) {
  std::vector<PairMatchResult> results;
  const int image_count = static_cast<int>(features.size());
  if (image_count < 2 || max_pair_gap < 1) {
    return results;
  }
  const int capped_gap = std::min(max_pair_gap, image_count / 2);
  std::set<std::pair<int, int>> seen;
  for (int i = 0; i < image_count; ++i) {
    for (int gap = 1; gap <= capped_gap; ++gap) {
      const int j = (i + gap) % image_count;
      const int a = std::min(i, j);
      const int b = std::max(i, j);
      if (!seen.insert({a, b}).second) {
        continue;
      }
      PairMatchResult result;
      result.image_a = a;
      result.image_b = b;
      const int direct_gap = b - a;
      result.gap = std::min(direct_gap, image_count - direct_gap);
      result.matches = match_features(
          features[static_cast<std::size_t>(a)],
          features[static_cast<std::size_t>(b)],
          ratio);
      results.push_back(std::move(result));
    }
  }
  std::sort(results.begin(), results.end(), [](const PairMatchResult& lhs, const PairMatchResult& rhs) {
    if (lhs.gap != rhs.gap) {
      return lhs.gap < rhs.gap;
    }
    if (lhs.image_a != rhs.image_a) {
      return lhs.image_a < rhs.image_a;
    }
    return lhs.image_b < rhs.image_b;
  });
  return results;
}

void save_matches_preview(
    const std::string& image_path_a,
    const std::string& image_path_b,
    const FeatureSet& features_a,
    const FeatureSet& features_b,
    const std::vector<Match>& matches,
    const std::string& output_path) {
  cv::Mat image_a = cv::imread(image_path_a, cv::IMREAD_COLOR);
  cv::Mat image_b = cv::imread(image_path_b, cv::IMREAD_COLOR);
  if (image_a.empty() || image_b.empty()) {
    throw std::runtime_error("no se pudieron leer imagenes para vista de matches");
  }
  cv::Mat canvas(image_a.rows, image_a.cols + image_b.cols, image_a.type());
  image_a.copyTo(canvas(cv::Rect(0, 0, image_a.cols, image_a.rows)));
  image_b.copyTo(canvas(cv::Rect(image_a.cols, 0, image_b.cols, image_b.rows)));

  for (std::size_t i = 0; i < matches.size(); ++i) {
    const Match& match = matches[i];
    const Keypoint& ka = features_a.keypoints[static_cast<std::size_t>(match.query_index)];
    const Keypoint& kb = features_b.keypoints[static_cast<std::size_t>(match.train_index)];
    const cv::Point point_a(
        static_cast<int>(std::lround(ka.x)),
        static_cast<int>(std::lround(ka.y)));
    const cv::Point point_b(
        static_cast<int>(std::lround(kb.x)) + image_a.cols,
        static_cast<int>(std::lround(kb.y)));
    const unsigned char green = static_cast<unsigned char>(80 + (i * 37) % 175);
    const cv::Scalar color(0, green, static_cast<unsigned char>(255 - green));
    cv::line(canvas, point_a, point_b, color, 1, cv::LINE_AA);
    cv::circle(canvas, point_a, 2, color, 1, cv::LINE_AA);
    cv::circle(canvas, point_b, 2, color, 1, cv::LINE_AA);
  }
  const std::string label = "matches: " + std::to_string(matches.size());
  cv::putText(canvas, label, cv::Point(12, 28), cv::FONT_HERSHEY_SIMPLEX, 0.75,
              cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
  cv::putText(canvas, label, cv::Point(12, 28), cv::FONT_HERSHEY_SIMPLEX, 0.75,
              cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
  if (!cv::imwrite(output_path, canvas)) {
    throw std::runtime_error("no se pudo escribir vista de matches: " + output_path);
  }
}

}  // namespace scanner
