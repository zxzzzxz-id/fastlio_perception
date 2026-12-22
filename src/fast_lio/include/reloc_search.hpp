#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_set>
#include <vector>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace fast_lio
{
// Correlative scan matching in x, y and yaw. Keep z and tilt from the prior.
// Translation increments are whole voxels, so each point is rotated and
// quantized only once per yaw, independent of the number of XY offsets.
class RelocSearch
{
  using Cell = std::array<int, 3>;
  struct Hash
  {
    std::size_t operator()(const Cell & c) const
    {
      return c[0] * 73856093u ^ c[1] * 19349663u ^ c[2] * 83492791u;
    }
  };
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  std::unordered_set<Cell, Hash> occupied_;
  double step_;

  Cell cell(const Eigen::Vector3f & p) const
  {
    return {static_cast<int>(std::floor(p.x() / step_)),
            static_cast<int>(std::floor(p.y() / step_)),
            static_cast<int>(std::floor(p.z() / step_))};
  }

public:
  explicit RelocSearch(const Cloud & map, double step) : step_(step)
  {
    for (const auto & p : map) {
      occupied_.insert(cell(p.getVector3fMap()));
    }
  }

  struct Result
  {
    Eigen::Matrix4f pose;
    double score;
    double alternate;
  };

  Result find(const Cloud & source, const Eigen::Matrix4f & prior, double radius,
              double yaw_limit, double yaw_step) const
  {
    struct Candidate { int dx, dy, da, hits; };
    const int n = static_cast<int>(std::floor(radius / step_));
    const int m = static_cast<int>(std::floor(yaw_limit / yaw_step));
    const auto rotation = [&](int da) -> Eigen::Matrix3f {
      return Eigen::AngleAxisf(da * yaw_step * M_PI / 180.0, Eigen::Vector3f::UnitZ()) *
             prior.block<3, 3>(0, 0);
    };

    std::vector<Candidate> candidates;
    std::vector<Cell> points;
    points.reserve(source.size());
    for (int da = -m; da <= m; ++da) {
      const auto rot = rotation(da);
      points.clear();
      for (const auto & p : source) {
        points.push_back(cell(rot * p.getVector3fMap() + prior.block<3, 1>(0, 3)));
      }
      for (int dy = -n; dy <= n; ++dy) {
        for (int dx = -n; dx <= n; ++dx) {
          if (std::hypot(dx, dy) * step_ > radius) continue;
          int hits = 0;
          for (const auto & c : points) {
            hits += occupied_.count({c[0] + dx, c[1] + dy, c[2]});
          }
          candidates.push_back({dx, dy, da, hits});
        }
      }
    }

    const auto best = *std::max_element(candidates.begin(), candidates.end(),
      [](const Candidate & a, const Candidate & b) { return a.hits < b.hits; });
    // Nearby bins may converge to the same pose. Check for other peaks
    // outside that neighborhood before trusting a recovery.
    int alternate = 0;
    for (const auto & c : candidates) {
      if (std::hypot(c.dx - best.dx, c.dy - best.dy) > 2.0 ||
          std::abs(c.da - best.da) > 2) {
        alternate = std::max(alternate, c.hits);
      }
    }
    Eigen::Matrix4f pose = prior;
    pose.block<3, 3>(0, 0) = rotation(best.da);
    pose(0, 3) += best.dx * step_;
    pose(1, 3) += best.dy * step_;
    const double count = static_cast<double>(source.size());
    return {pose, best.hits / count, alternate / count};
  }
};
}  // namespace fast_lio
