// Offline tests of the existing callback; no sensor or FAST-LIO is started.
#define GROUND_SEGMENTATION_NO_MAIN
#include "../src/ground_segmentation_node.cc"

#include <algorithm>
#include <iostream>
#include <limits>

namespace {
void require(bool condition, const std::string &message) {
  if (!condition) throw std::runtime_error(message);
}

struct CallbackFixture {
  std::shared_ptr<SegmentationNode> node;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::vector<sensor_msgs::msg::PointCloud2> grounds, obstacles;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr ground_sub, obstacle_sub;
  using Grid = nav_msgs::msg::OccupancyGrid;
  std::vector<Grid> grids;
  rclcpp::Subscription<Grid>::SharedPtr grid_sub;
  Eigen::Affine3d body_from_lidar = Eigen::Affine3d::Identity();

  CallbackFixture(bool inverted, bool restamp) {
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    options.arguments({"--ros-args", "--params-file", OBSTACLE_PARAMS_FILE});
    options.parameter_overrides({rclcpp::Parameter("restamp_output", restamp)});
    node = std::make_shared<SegmentationNode>(options);
    ground_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
        node->outputs_->ground_pub_->get_topic_name(), rclcpp::QoS(10),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {grounds.push_back(*msg);});
    obstacle_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
        node->outputs_->obstacle_pub_->get_topic_name(), rclcpp::QoS(10),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {obstacles.push_back(*msg);});
    grid_sub = node->create_subscription<Grid>(
        node->outputs_->grid_pub_->get_topic_name(), rclcpp::QoS(1),
        [this](Grid::ConstSharedPtr msg) { grids.push_back(*msg); });
    executor.add_node(node);
    body_from_lidar.translation() = Eigen::Vector3d(-0.03911, 0, node->params_.fit.sensor_height);
    if (inverted) body_from_lidar.linear() = Eigen::Vector3d(1, -1, -1).asDiagonal();
  }

  void setStaticTransform() {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "base_link";
    tf.child_frame_id = "livox_frame";
    tf.header.stamp.sec = 1000;
    tf.transform.translation.x = body_from_lidar.translation().x();
    tf.transform.translation.z = body_from_lidar.translation().z();
    const Eigen::Quaterniond q(body_from_lidar.linear());
    tf.transform.rotation.w = q.w(); tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y(); tf.transform.rotation.z = q.z();
    require(node->tf_buffer_->setTransform(tf, "offline_test", true), "static TF rejected");
  }

  sensor_msgs::msg::PointCloud2::SharedPtr input(int stamp = 123) {
    PointCloud cloud;
    auto add = [&](double x, double y, double z) {
      const Eigen::Vector3d lidar = body_from_lidar.inverse() * Eigen::Vector3d(x, y, z);
      cloud.emplace_back(lidar.x(), lidar.y(), lidar.z());
    };
    // Ground points with the original radial/angle bins and LiDAR origin.
    for (int a = 0; a < 360; ++a) {
      const double angle = (a + 0.5) * M_PI / 180;
      for (int r = 10; r < 80; ++r) add(r * .1 * std::cos(angle), r * .1 * std::sin(angle), 0);
    }
    // Sample on both sides of the configured height band, in base_link.
    add(2, 0, .20); add(2, .02, .29); add(2, .04, 1.49);
    add(2, .06, .14); add(2, .08, 1.51);
    add(.1, 0, .20);   // Inside the vehicle box.
    add(.65, 0, .20);  // Outside the MID-360 box.
    cloud.emplace_back(1, 0, std::numeric_limits<float>::quiet_NaN());
    auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pcl::toROSMsg(cloud, *msg);
    msg->header.frame_id = "livox_frame";
    msg->header.stamp.sec = stamp;
    msg->header.stamp.nanosec = 42;
    return msg;
  }

  void process(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    node->scanCallback(msg);
    executor.spin_some();
  }
};

void checkCallback(bool inverted, bool restamp) {
  CallbackFixture f(inverted, restamp);
  auto msg = f.input();
  f.process(msg);
  require(f.grids.empty() && f.grounds.empty() && f.obstacles.empty(), "missing TF published an observation");
  f.setStaticTransform();
  f.process(msg);
  require(f.grounds.size() == 1 && f.obstacles.size() == 1, "valid static TF did not publish");
  require(f.grounds.back().width > 24000, "ground cloud was lost");
  const auto &params = f.node->params_;
  const auto expected = 3u + !params.insideBody({.1, 0., .20}) + !params.insideBody({.65, 0., .20});
  require(f.obstacles.back().width == expected, "obstacle height or body filter failed");
  require(f.grounds.back().header.frame_id == "livox_frame", "output frame was changed");
  require(f.grounds.back().header.stamp == f.obstacles.back().header.stamp, "output times differ");
  if (!restamp) require(f.grounds.back().header.stamp == msg->header.stamp, "sample time changed");
  else require(f.grounds.back().header.stamp != msg->header.stamp, "restamp was not preserved");
  PointCloud ground, obstacle;
  pcl::fromROSMsg(f.grounds.back(), ground);
  pcl::fromROSMsg(f.obstacles.back(), obstacle);
  for (const auto &point : ground) {
    const Eigen::Vector3d body = f.body_from_lidar * Eigen::Vector3d(point.x, point.y, point.z);
    require(body.z() < f.node->obstacle_min_height_, "obstacle was also sent to ground");
  }
  for (const auto &point : obstacle) {
    const Eigen::Vector3d body = f.body_from_lidar * Eigen::Vector3d(point.x, point.y, point.z);
    require(body.z() >= f.node->obstacle_min_height_ && body.z() <= f.node->params_.max_height,
            "output coordinates/heights changed");
  }
  f.process(f.input(2000000000));  // Static TF also works far after its publication stamp.
  require(f.grounds.size() == 2, "static TF incorrectly depends on timestamp proximity");
  require(f.grids.size() == 2, "missing observation grids");
  const auto &g = f.grids.back();
  require(g.header.frame_id == "base_link" && g.header.stamp == f.obstacles.back().header.stamp,
          "incorrect grid frame or time");
  const int x = (2.0 - g.info.origin.position.x) / g.info.resolution;
  const int y = -g.info.origin.position.y / g.info.resolution;
  require(g.data.at(y * g.info.width + x) == 100, "obstacle missing in base frame");
  require(std::all_of(g.data.begin(), g.data.end(), [](int v) { return v == -1 || v == 100; }),
          "only obstacle hits may change unknown cells");
  msg->header.frame_id = "missing_lidar_frame";
  f.process(msg);
  require(f.grids.size() == 2 && f.grounds.size() == 2 && f.obstacles.size() == 2,
          "TF failure published empty or fallback observations");
  auto empty = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(PointCloud{}, *empty);
  empty->header.frame_id = "livox_frame";
  f.process(empty);
  require(f.grids.size() == 3 && std::all_of(f.grids.back().data.begin(),
          f.grids.back().data.end(), [](int v) { return v == -1; }),
          "a new empty scan retained stale cells");
}
void checkObstacleProjection() {
  CallbackFixture f(false, false);
  f.setStaticTransform();
  auto scan = [&](std::initializer_list<float> ranges) {
    PointCloud cloud;
    for (const float r : ranges) cloud.emplace_back(r, 0.f, 0.f);
    auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pcl::toROSMsg(cloud, *msg);
    msg->header.frame_id = "livox_frame";
    f.process(msg);
  };
  auto cell = [&](int offset) {
    const auto &grid = f.grids.back();
    return grid.data.at(grid.data.size() / 2 + offset);
  };
  scan({2.f, 3.f});
  require(cell(20) == -1 && cell(40) == 100 && cell(60) == 100 && cell(61) == -1,
          "only the two obstacle cells should be occupied");
  scan({3.f});
  require(cell(40) == -1 && cell(60) == 100, "a moved obstacle left a ghost");
  scan({2.f});
  require(cell(60) == -1, "occluded space should be unknown");
}

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    checkObstacleProjection();
    for (bool inverted : {false, true}) for (bool restamp : {false, true}) {
      checkCallback(inverted, restamp);
    }
    {
      CallbackFixture production(true, true);
      require(production.node->obstacle_min_height_ == .15 &&
              production.node->params_.max_height == 1.5,
              "unexpected configured obstacle heights");
      rclcpp::NodeOptions config;
      config.arguments({"--ros-args", "--params-file", OBSTACLE_PARAMS_FILE});
      rclcpp::Node difference("map_difference", config);
      const dynamic_obstacles::Parameters shared(difference);
      const auto &raw = production.node->params_;
      require(raw.fit.max_dist_to_line == .10 && shared.fit.max_dist_to_line == .04,
              "LineFit tolerances must be scoped to each node");
      require(raw.fit.r_max_square == shared.fit.r_max_square &&
              raw.fit.sensor_height == shared.fit.sensor_height &&
              raw.self_filter_enabled == shared.self_filter_enabled &&
              raw.box_min == shared.box_min && raw.box_max == shared.box_max,
              "different sensor or vehicle parameters for the same LiDAR");
      require(raw.insideBody(raw.box_min) == raw.self_filter_enabled &&
              shared.insideBody(shared.box_max) == shared.self_filter_enabled &&
              !raw.insideBody(raw.box_max + Eigen::Vector3d::UnitX() * .001),
              "self-filter switch or inclusive boundaries disagree");
    }
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("gravity_aligned_frame", "base_link_hf")});
    bool rejected = false;
    try {auto invalid = std::make_shared<SegmentationNode>(options);}
    catch (const std::invalid_argument &) {rejected = true;}
    require(rejected, "high-frequency frame accepted as installation frame");
    std::cout << "PASS: static TF, upright/inverted clouds, "
                 "height band, filtering, original coordinates, timestamps and TF failure\n";
  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
