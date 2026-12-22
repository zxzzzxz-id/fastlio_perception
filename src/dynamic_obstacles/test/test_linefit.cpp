#include "ground_segmentation/ground_segmentation.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
void require(bool condition, const std::string &message) {
  if (!condition) throw std::runtime_error(message);
}

void checkLibraryPartitionsAndInvalidPoints() {
  for (const auto counts : {std::pair<int, int>{5, 4}, {3, 8}}) {
    GroundSegmentationParams p(0.6154);
    p.n_segments = counts.first;
    p.n_threads = counts.second;
    p.n_bins = 120;
    p.min_slope = -0.4;
    p.line_search_angle = 0.0;  // Neighbors must not mask an unprocessed segment.
    PointCloud cloud;
    for (int a = 0; a < p.n_segments; ++a) {
      const double angle = -M_PI + (a + 0.5) * 2 * M_PI / p.n_segments;
      for (int r = 0; r < 17; ++r) {
        const double d = 1.0 + 0.2 * r;
        cloud.emplace_back(d * std::cos(angle), d * std::sin(angle), -p.sensor_height);
      }
    }
    GroundSegmentation segmenter(p);
    std::vector<int> labels;
    segmenter.segment(cloud, &labels);
    require(std::count(labels.begin(), labels.end(), 1) == cloud.size(),
            "segment/point thread remainders lost ground points");

    const size_t valid = cloud.size();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    cloud.emplace_back(nan, 0, 0);
    cloud.emplace_back(0, inf, 0);
    cloud.emplace_back(1, 0, nan);
    cloud.emplace_back(1, 0, -inf);
    segmenter.segment(cloud, &labels);
    require(std::count(labels.begin(), labels.end(), 1) == valid,
            "invalid points corrupted valid ground labels");
    require(std::all_of(labels.begin() + valid, labels.end(), [](int v) {return v == 0;}),
            "invalid points received ground labels");
  }

  GroundSegmentationParams p(0.6154);
  p.n_segments = 3;
  p.n_threads = 8;
  p.min_slope = -0.4;
  PointCloud small;
  for (float r : {1.0f, 1.8f, 2.6f}) small.emplace_back(r, 0, -p.sensor_height);
  std::vector<int> labels;
  GroundSegmentation(p).segment(small, &labels);
  require(std::count(labels.begin(), labels.end(), 1) == 3,
          "fewer points/segments than threads were lost");
}
}  // namespace

int main() {
  checkLibraryPartitionsAndInvalidPoints();
}
