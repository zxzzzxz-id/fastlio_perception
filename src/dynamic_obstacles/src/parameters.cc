#include "dynamic_obstacles/parameters.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

namespace dynamic_obstacles {
namespace {
double sensorHeight(const YAML::Node &mid360) {
  const auto t = mid360["robot_extrinsic"]["lidar_to_robot_T"].as<std::vector<double>>();
  // base_link 的原点在地面，安装平移的 z 分量就是 LineFit 离地高度。
  if (t.size() != 3 || !std::isfinite(t[2]) || t[2] <= 0.) {
    throw std::invalid_argument("expected lidar_to_robot_T = [x, y, positive height] in mid360.yaml");
  }
  return t[2];
}
}  // namespace

Parameters::Parameters(rclcpp::Node &node)
    : Parameters(node, YAML::LoadFile(node.declare_parameter<std::string>(
                           "mount_config", ament_index_cpp::get_package_share_directory("fast_lio") +
                                               "/config/mapping/mid360.yaml"))) {}

Parameters::Parameters(rclcpp::Node &node, const YAML::Node &mid360)
    : fit(sensorHeight(mid360)) {
  const auto body = mid360["self_filter"];
  self_filter_enabled = body["enable"].as<bool>();
  const auto lo = body["box_min"].as<std::vector<double>>();
  const auto hi = body["box_max"].as<std::vector<double>>();
  if (lo.size() != 3 || hi.size() != 3) throw std::invalid_argument("self_filter box size");
  box_min = Eigen::Map<const Eigen::Vector3d>(lo.data());
  box_max = Eigen::Map<const Eigen::Vector3d>(hi.data());
  if (!box_min.allFinite() || !box_max.allFinite() ||
      (box_min.array() >= box_max.array()).any()) {
    throw std::invalid_argument("self_filter requires finite box_min < box_max");
  }

  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  descriptor.description = "Derived from mount_config";
  node.declare_parameter("sensor_height", fit.sensor_height, descriptor, true);
  node.declare_parameter("self_filter.enable", self_filter_enabled, descriptor, true);
  node.declare_parameter("self_filter.box_min", lo, descriptor, true);
  node.declare_parameter("self_filter.box_max", hi, descriptor, true);

  auto positive = [&node](const char *name, double value) {
    const double x = node.declare_parameter(name, value);
    if (!std::isfinite(x) || x <= 0) throw std::invalid_argument(name);
    return x;
  };
  const double range = positive("r_max", std::sqrt(fit.r_max_square));
  fit.r_max_square = range * range;
  fit.max_dist_to_line = positive("max_dist_to_line", fit.max_dist_to_line);
  max_height = positive("obstacle_max_height", 1.5);
}
}  // namespace dynamic_obstacles
