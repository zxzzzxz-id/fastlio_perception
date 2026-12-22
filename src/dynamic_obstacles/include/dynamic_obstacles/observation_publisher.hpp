#pragma once

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <Eigen/Geometry>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace dynamic_obstacles {
class ObservationPublisher {
 public:
  using Grid = nav_msgs::msg::OccupancyGrid;
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  /** @brief 共用车体轮廓和障碍栅格配置。r_max 为雷达水平范围（米）。 */
  ObservationPublisher(rclcpp::Node &node, double r_max, const std::string &frame)
      : range_(r_max), frame_(frame) {
    grid_resolution_ = node.declare_parameter("grid_resolution", 0.05);
    if (!(grid_resolution_ > 0 && r_max > 0 && r_max / grid_resolution_ <= 4096)) {
      throw std::invalid_argument("Expected 0 < r_max/grid_resolution <= 4096 with positive distances");
    }
    grid_pub_ = node.create_publisher<Grid>("segmentation/obstacle_grid", rclcpp::QoS(1));
    // 轮廓随车体 TF 更新，尺寸独立于回波自滤波盒。
    const auto size = node.declare_parameter<std::vector<double>>("chassis_size", {0.60, 0.60});
    if (size.size() != 2 || !std::isfinite(size[0]) || !std::isfinite(size[1]) ||
        size[0] <= 0 || size[1] <= 0) {
      throw std::invalid_argument("chassis_size requires positive length and width in metres");
    }
    outline_pub_ = node.create_publisher<Marker>("chassis_outline", rclcpp::QoS(1));
    outline_.type = Marker::LINE_STRIP;
    outline_.pose.orientation.w = 1.0;
    outline_.frame_locked = true;
    outline_.scale.x = 0.045;
    outline_.color.g = outline_.color.b = outline_.color.a = 1.0f;
    outline_.lifetime.sec = 1;
    const double x = size[0] / 2, y = size[1] / 2;
    for (const auto &corner : std::vector<std::pair<double, double>>{
             {x, y}, {-x, y}, {-x, -y}, {x, -y}, {x, y}}) {
      geometry_msgs::msg::Point point;
      point.x = corner.first;
      point.y = corner.second;
      point.z = 0.16;
      outline_.points.push_back(point);
    }
    const auto output_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    ground_pub_ = node.create_publisher<sensor_msgs::msg::PointCloud2>(
        "segmentation/ground", output_qos);
    obstacle_pub_ = node.create_publisher<sensor_msgs::msg::PointCloud2>(
        "segmentation/obstacle", output_qos);
  }

  /** @brief 发布同一时刻的雷达系点云及车体系栅格。变换平移单位为米。 */
  void publish(const Cloud &ground_cloud, const Cloud &obstacle_cloud,
               const Eigen::Affine3d &base_from_cloud, const std_msgs::msg::Header &header) {
    auto ground_msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    auto obstacle_msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pcl::toROSMsg(ground_cloud, *ground_msg);
    pcl::toROSMsg(obstacle_cloud, *obstacle_msg);
    ground_msg->header = header;
    obstacle_msg->header = header;
    // 每帧只投影障碍点，其他格保持未知。
    Grid grid;
    grid.header = header;
    grid.header.frame_id = frame_;
    grid.info.map_load_time = grid.header.stamp;
    grid.info.resolution = grid_resolution_;
    const int half = std::ceil(range_ / grid_resolution_);
    const int side = 2 * half + 1;
    grid.info.width = grid.info.height = side;
    auto &origin = grid.info.origin;
    origin.orientation.w = 1.0;
    origin.position.x = base_from_cloud.translation().x() - (half + 0.5) * grid_resolution_;
    origin.position.y = base_from_cloud.translation().y() - (half + 0.5) * grid_resolution_;
    grid.data.assign(side * side, -1);
    for (const auto &p : obstacle_cloud) {
      const Eigen::Vector3d base = base_from_cloud * Eigen::Vector3d(p.x, p.y, p.z);
      const double x = (base.x() - origin.position.x) / grid_resolution_;
      const double y = (base.y() - origin.position.y) / grid_resolution_;
      if (x >= 0 && x < side && y >= 0 && y < side) {
        grid.data[static_cast<int>(y) * side + static_cast<int>(x)] = 100;
      }
    }
    outline_.header = grid.header;
    outline_pub_->publish(outline_);
    grid_pub_->publish(grid);
    ground_pub_->publish(*ground_msg);
    obstacle_pub_->publish(*obstacle_msg);
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<Grid>::SharedPtr grid_pub_;
  using Marker = visualization_msgs::msg::Marker;
  rclcpp::Publisher<Marker>::SharedPtr outline_pub_;
  Marker outline_;
  double grid_resolution_;

 private:
  double range_;
  std::string frame_;
};
}  // namespace dynamic_obstacles
