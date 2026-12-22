#pragma once

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>

#include "ground_segmentation/ground_segmentation.h"

namespace YAML { class Node; }

namespace dynamic_obstacles {
struct Parameters {
  GroundSegmentationParams fit;
  bool self_filter_enabled;
  Eigen::Vector3d box_min, box_max;
  double max_height;

  /** @brief 节点初始化时读取一次雷达和车体参数，距离单位为米。
   * @throws std::invalid_argument 距离非正或车体系过滤盒无效。
   */
  explicit Parameters(rclcpp::Node &node);

  /** @brief 车体系回波（米）在启用的自滤框内或边界上时返回 true。 */
  bool insideBody(const Eigen::Vector3d &p) const {
    return self_filter_enabled && (p.array() >= box_min.array()).all() &&
           (p.array() <= box_max.array()).all();
  }

 private:
  Parameters(rclcpp::Node &node, const YAML::Node &mid360);
};
}  // namespace dynamic_obstacles
