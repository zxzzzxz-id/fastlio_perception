#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include "dynamic_obstacles/observation_publisher.hpp"
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "dynamic_obstacles/parameters.hpp"

class SegmentationNode : public rclcpp::Node {
public:
  SegmentationNode(const rclcpp::NodeOptions &node_options);
  void scanCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  using LivoxScan = livox_ros_driver2::msg::CustomMsg;
  std::unique_ptr<dynamic_obstacles::ObservationPublisher> outputs_;
  rclcpp::Subscription<LivoxScan>::SharedPtr livox_sub_;
  void processCloud(pcl::PointCloud<pcl::PointXYZ> cloud, const std_msgs::msg::Header &header);
  const dynamic_obstacles::Parameters params_;
  GroundSegmentation segmenter_;
  std::string gravity_aligned_frame_;
  const std::string self_filter_frame_{"base_link"};
  double obstacle_min_height_;
  bool restamp_output_{true};
};

SegmentationNode::SegmentationNode(const rclcpp::NodeOptions &node_options)
    : Node("ground_segmentation", node_options), params_(*this), segmenter_(params_.fit) {
  gravity_aligned_frame_ =
      this->declare_parameter("gravity_aligned_frame", "base_link");

  obstacle_min_height_ = declare_parameter("obstacle_min_height", 0.15);
  if (!std::isfinite(obstacle_min_height_) || obstacle_min_height_ > params_.max_height) {
    throw std::invalid_argument("invalid obstacle height range");
  }
  restamp_output_ = this->declare_parameter("restamp_output", restamp_output_);
  if (!gravity_aligned_frame_.empty() &&
      gravity_aligned_frame_ != self_filter_frame_) {
    throw std::invalid_argument(
        "Flat-ground segmentation requires gravity_aligned_frame to match "
        "base_link, or be empty for an upright LiDAR; "
        "base_link_hf is not an installation frame");
  }
  const double r_max = std::sqrt(params_.fit.r_max_square);
  auto input_topic = declare_parameter<std::string>("input_topic", "/livox/lidar/pointcloud");
  // Some recordings contain only CustomMsg. Select exactly one input per scan.
  const auto custom_topic = declare_parameter<std::string>("custom_topic", "");
  if (custom_topic.empty()) {
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic, rclcpp::SensorDataQoS(),
        std::bind(&SegmentationNode::scanCallback, this, std::placeholders::_1));
  } else {
    input_topic = custom_topic;
    livox_sub_ = create_subscription<LivoxScan>(
        input_topic, rclcpp::SensorDataQoS(), [this](LivoxScan::ConstSharedPtr msg) {
          pcl::PointCloud<pcl::PointXYZ> cloud;
          cloud.reserve(msg->points.size());
          for (const auto &p : msg->points) cloud.emplace_back(p.x, p.y, p.z);
          processCloud(std::move(cloud), msg->header);
        });
  }
  outputs_ = std::make_unique<dynamic_obstacles::ObservationPublisher>(*this, r_max, self_filter_frame_);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  RCLCPP_INFO(
      this->get_logger(),
      "Segmentation initialized: input=%s, obstacle=%s, max_range=%.2fm, "
      "self_filter=%s frame=%s box=[%.2f %.2f %.2f]-[%.2f %.2f %.2f]m, restamp=%s",
      input_topic.c_str(), outputs_->obstacle_pub_->get_topic_name(), r_max,
      params_.self_filter_enabled ? "on" : "off", self_filter_frame_.c_str(),
      params_.box_min.x(), params_.box_min.y(), params_.box_min.z(),
      params_.box_max.x(), params_.box_max.y(), params_.box_max.z(),
      restamp_output_ ? "on" : "off");
}

void SegmentationNode::scanCallback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::fromROSMsg(*msg, cloud);
  processCloud(std::move(cloud), msg->header);
}

void SegmentationNode::processCloud(
    pcl::PointCloud<pcl::PointXYZ> cloud, const std_msgs::msg::Header &header) {
  pcl::PointCloud<pcl::PointXYZ> filtered_cloud;
  std::vector<double> point_heights;
  filtered_cloud.reserve(cloud.size());
  point_heights.reserve(cloud.size());

  // One installation TF supplies both body coordinates and rotation-only
  // LineFit coordinates. Static TF is valid at every input timestamp.
  Eigen::Affine3d base_from_cloud = Eigen::Affine3d::Identity();
  if (header.frame_id != self_filter_frame_) {
    try {
      const auto tf_stamped = tf_buffer_->lookupTransform(
          self_filter_frame_, header.frame_id, header.stamp);
      base_from_cloud.translation() = Eigen::Vector3d(
          tf_stamped.transform.translation.x,
          tf_stamped.transform.translation.y,
          tf_stamped.transform.translation.z);
      base_from_cloud.linear() = Eigen::Quaterniond(
          tf_stamped.transform.rotation.w,
          tf_stamped.transform.rotation.x,
          tf_stamped.transform.rotation.y,
          tf_stamped.transform.rotation.z).normalized().toRotationMatrix();
    } catch (tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "Skipping scan: installation TF %s -> %s unavailable: %s",
          header.frame_id.c_str(), self_filter_frame_.c_str(), ex.what());
      return;
    }
  }

  for (const auto &point : cloud) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      continue;
    }
    const Eigen::Vector3d point_cloud(point.x, point.y, point.z);
    const Eigen::Vector3d point_base = base_from_cloud * point_cloud;
    if (params_.insideBody(point_base)) {
      continue;
    }
    filtered_cloud.push_back(point);
    point_heights.push_back(point_base.z());
  }
  cloud.swap(filtered_cloud);
  pcl::PointCloud<pcl::PointXYZ> cloud_transformed;

  std::vector<int> labels;

  bool is_original_pc = true;
  if (!cloud.empty() && !gravity_aligned_frame_.empty()) {
    // Keep the LiDAR origin, radial bins and ground z=-sensor_height.
    Eigen::Affine3d aligned_from_cloud = Eigen::Affine3d::Identity();
    aligned_from_cloud.linear() = base_from_cloud.linear();
    pcl::transformPointCloud(cloud, cloud_transformed, aligned_from_cloud);
    is_original_pc = false;
  }

  // Trick to avoid PC copy if we do not transform.
  const pcl::PointCloud<pcl::PointXYZ> &cloud_proc =
      is_original_pc ? cloud : cloud_transformed;

  segmenter_.segment(cloud_proc, &labels);
  pcl::PointCloud<pcl::PointXYZ> ground_cloud, obstacle_cloud;
  for (size_t i = 0; i < cloud.size(); ++i) {
    // Points beyond r_max have label 0 as well, but label 0 means "not ground",
    // not necessarily "valid obstacle". Vehicle returns are handled only by
    // the base_link box above; there is no minimum-radius filter.
    const double range_square =
        cloud_proc[i].x * cloud_proc[i].x +
        cloud_proc[i].y * cloud_proc[i].y;
    if (range_square >= params_.fit.r_max_square) {
      continue;
    }
    // Flat ground: base_link z=0 is the ground. A low obstacle may receive
    // a Ground label when max_dist_to_line exceeds obstacle_min_height.
    const double z_above_ground = point_heights[i];
    if (z_above_ground >= obstacle_min_height_ &&
        z_above_ground <= params_.max_height) {
      obstacle_cloud.push_back(cloud[i]);
    } else if (labels[i] == 1 && z_above_ground < obstacle_min_height_) {
      ground_cloud.push_back(cloud[i]);
    }
  }
  auto output = header;
  if (restamp_output_) {output.stamp = now();}
  outputs_->publish(ground_cloud, obstacle_cloud, base_from_cloud, output);
}

#ifndef GROUND_SEGMENTATION_NO_MAIN
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<SegmentationNode>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
#endif
