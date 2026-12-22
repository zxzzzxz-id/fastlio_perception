#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/segment_differences.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/buffer_core.h>
#include <tf2_ros/transform_listener.h>
#include <dynamic_obstacles/parameters.hpp>
#include <dynamic_obstacles/observation_publisher.hpp>

namespace
{
using Clock = std::chrono::steady_clock;
using Msg = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;
using Pose = geometry_msgs::msg::PoseStamped;
using Publisher = rclcpp::Publisher<Msg>::SharedPtr;
using Point = pcl::PointXYZ;
using Matrix = Eigen::Isometry3d;

double ms(Clock::time_point since)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - since).count();
}

int64_t stamp(const std_msgs::msg::Header & h)
{
  return int64_t(h.stamp.sec) * 1000000000LL + h.stamp.nanosec;
}

template<class T, class Q>
Matrix rigid(const T & t, const Q & q)
{
  Matrix m = Matrix::Identity();
  Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
  m.translation() = Eigen::Vector3d(t.x, t.y, t.z);
  if (!m.translation().allFinite() || !(std::abs(rotation.norm() - 1.) < .01)) {
    throw std::invalid_argument("invalid_pose");
  }
  m.linear() = rotation.normalized().toRotationMatrix();
  return m;
}

struct Result
{
  PointCloud::Ptr points = pcl::make_shared<PointCloud>();
  size_t clusters = 0;
  double query = 0, total = 0;
};

class Difference : public rclcpp::Node
{
public:
  Difference()
  : Node("map_difference"), listener_(tf_, this, false), params_(*this)
  {
    const auto file = declare_parameter<std::string>("pcd_file", "");
    variant_ = declare_parameter<std::string>("variant", "compare");
    if (variant_ != "direct" && variant_ != "linefit" && variant_ != "compare") {
      throw std::invalid_argument("variant: direct, linefit, compare");
    }
    distance_ = positive("match_distance", .08);
    timeout_ms_ = positive("timeout_s", .25) * 1000;
    jump_m_ = positive("jump_m", .5);
    jump_rad_ = positive("jump_rad", .6);
    tolerance_ = positive("cluster_tolerance", .2);
    min_points_ = declare_parameter("min_cluster_points", 3);
    if (min_points_ < 1) {throw std::invalid_argument("min_cluster_points");}
    const auto metrics = declare_parameter<std::string>("metrics", "");
    if (!metrics.empty()) {
      if (std::ifstream(metrics)) {throw std::invalid_argument("metrics file already exists");}
      csv_.open(metrics);
      if (!csv_) {throw std::runtime_error("cannot open metrics");}
      csv_ << "stamp_ns,x,y,yaw,input,ground,a_points,a_clusters,b_points,b_clusters,"
        "wait_ms,pre_ms,a_query_ms,linefit_ms,b_query_ms,a_ms,b_ms,wall_ms,dropped\n";
    }
    if (variant_ != "direct") {linefit_ = std::make_unique<GroundSegmentation>(params_.fit);}
    const auto start = Clock::now();
    auto map = pcl::make_shared<PointCloud>();
    if (pcl::io::loadPCDFile(file, *map) < 0 || map->empty()) {
      throw std::runtime_error("invalid PCD: " + file);
    }
    map->is_dense = false;
    std::vector<int> indices;
    pcl::removeNaNFromPointCloud(*map, *map, indices);
    if (map->empty()) {throw std::runtime_error("PCD has no finite points");}
    tree_ = pcl::make_shared<pcl::search::KdTree<Point>>(false);
    tree_->setInputCloud(map);
    RCLCPP_INFO(get_logger(), "%s PCL %s target=%zu load+index=%.1f ms distance=%.3f m",
      variant_.c_str(), PCL_VERSION_PRETTY, map->size(), ms(start), distance_);

    const auto latched = rclcpp::QoS(1).transient_local();
    const auto sensor = rclcpp::SensorDataQoS().keep_last(1);
    background_ = create_publisher<Msg>("/perception_debug/background", latched);
    status_ = create_publisher<std_msgs::msg::String>("/perception_debug/status", latched);
    candidates_ = create_publisher<Msg>("/perception_debug/obstacle_candidates", sensor);
    if (variant_ == "compare") {direct_ = create_publisher<Msg>("/perception_debug/direct", sensor);}
    if (linefit_) {ground_ = create_publisher<Msg>("/perception_debug/ground", sensor);}
    if (declare_parameter("planning_output", false)) {
      planner_ = create_publisher<Msg>("/perception/obstacles", sensor);
      outputs_ = std::make_unique<dynamic_obstacles::ObservationPublisher>(*this, std::sqrt(params_.fit.r_max_square), "base_link");
    }
    // 仅显示副本降采样，搜索树保留原始 PCD 的全部有限点。
    pcl::VoxelGrid<Point> voxels;
    voxels.setInputCloud(map);
    voxels.setLeafSize(.05f, .05f, .05f);
    PointCloud preview;
    voxels.filter(preview);
    std_msgs::msg::Header header;
    header.frame_id = "map";
    publish(background_, preview, header);
    alignment_ = create_subscription<Pose>("/reloc/cloud_align", 5, [this](Pose::SharedPtr msg) {
        synced_ = false;
        last_stamp_ = 0;
        expected_ = msg;
        invalidate("waiting_for_reset");
        confirm();
      });
    odom_ = create_subscription<Odom>("/Odometry", rclcpp::SensorDataQoS(),
      [this](Odom::SharedPtr msg) {
        if (msg->header.frame_id != "odom" || msg->child_frame_id != "base_link") {return;}
        odom_sample_ = msg;
        confirm();
      });
    input_ = create_subscription<Msg>("/cloud_registered", sensor,
      [this](Msg::ConstSharedPtr msg) {
        if (!synced_) {return;}
        const auto ns = stamp(msg->header);
        if (ns <= reset_stamp_ || ns <= last_stamp_ || msg->header.frame_id != "odom") {
          invalidate("invalid_cloud_time_or_frame");
          return;
        }
        if (pending_) {
          ++dropped_;
          if (ms(first_pending_) > timeout_ms_) {
            pending_.reset();
            invalidate("missing_tf");
            first_pending_ = Clock::now();
          }
        } else {first_pending_ = Clock::now();}
        pending_ = msg;
        arrival_ = Clock::now();
        process();
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] {process();});
    state("waiting_for_alignment");
  }

private:
  double positive(const std::string & name, double value)
  {
    const double param = declare_parameter(name, value);
    if (!std::isfinite(param) || param <= 0.) {throw std::invalid_argument(name);}
    return param;
  }

  // 校正位姿可能在下一帧里程计才发布，两路回调也可能乱序。
  void confirm()
  {
    if (!expected_ || !odom_sample_ || expected_->header.frame_id != "odom") {return;}
    const auto ns = stamp(expected_->header);
    const auto odom_ns = stamp(odom_sample_->header);
    if (ns <= 0 || odom_ns < ns - 1000) {return;}
    const auto & a = expected_->pose;
    const auto & b = odom_sample_->pose.pose;
    try {
      if (!rigid(a.position, a.orientation).isApprox(rigid(b.position, b.orientation), 1e-5)) {return;}
    } catch (const std::invalid_argument &) {return;}
    reset_stamp_ = std::max(ns, odom_ns);
    expected_.reset();
    synced_ = true;
    state("waiting_for_scan");
  }

  void state(const std::string & message)
  {
    if (state_ == message) {return;}
    state_ = message;
    std_msgs::msg::String s;
    s.data = message;
    status_->publish(s);
    RCLCPP_INFO(get_logger(), "%s", message.c_str());
  }

  void invalidate(const std::string & reason)
  {
    if (pending_) {++dropped_; pending_.reset();}
    if (state_ == "valid") {
      // 调试层清屏。无效帧绝不能向控制器报告“无障碍”。
      for (const auto & pub : {ground_, candidates_, direct_}) {
        if (pub) {publish(pub, {}, last_header_);}
      }
      if (outputs_) {
        auto h = last_header_;
        h.frame_id = "livox_frame";
        publish(outputs_->obstacle_pub_, {}, h);
        publish(outputs_->ground_pub_, {}, h);
      }
    }
    state(reason);
  }

  Matrix lookup(const char * parent, const char * child, int64_t ns)
  {
    const auto at = tf2::TimePoint(std::chrono::nanoseconds(ns));
    const auto t = tf_.lookupTransform(parent, child, at).transform;
    return rigid(t.translation, t.rotation);
  }

  void process()
  {
    if (!synced_) {return;}
    if (state_ == "valid" && ms(last_valid_) > timeout_ms_) {invalidate("stale_input");}
    if (!pending_) {return;}
    if (ms(arrival_) > timeout_ms_) {invalidate("missing_tf"); return;}
    const auto ns = stamp(pending_->header);
    try {
      const auto start = Clock::now();
      const auto map_from_odom = lookup("map", "odom", ns);
      const auto base_from_odom = lookup("base_link", "odom", ns);
      const auto installation = lookup("base_link", "livox_frame", ns);
      const auto pose = map_from_odom * base_from_odom.inverse();
      if (last_stamp_ > 0) {
        const auto delta = last_pose_.inverse() * pose;
        if (delta.translation().norm() > jump_m_ ||
          Eigen::AngleAxisd(delta.linear()).angle() > jump_rad_) {
          synced_ = false;
          invalidate("pose_jump_realign");
          return;
        }
      }
      compute(start, map_from_odom, base_from_odom, installation, pose);
    } catch (const tf2::TransformException &) {
      // 同一帧 TF 可以在点云之后到达，定时器在时限内重试。
    } catch (const std::exception & e) {invalidate(e.what());}
  }

  Result difference(const PointCloud::Ptr & points)
  {
    Result r;
    const auto start = Clock::now();
    pcl::getPointCloudDifference(*points, distance_ * distance_, tree_, *r.points);
    r.query = ms(start);
    if (csv_.is_open() && r.points->size() >= size_t(min_points_)) {
      pcl::EuclideanClusterExtraction<Point> clusters;
      clusters.setClusterTolerance(tolerance_);
      clusters.setMinClusterSize(min_points_);
      clusters.setInputCloud(r.points);
      std::vector<pcl::PointIndices> groups;
      clusters.extract(groups);
      r.clusters = groups.size();
    }
    r.total = ms(start);
    return r;
  }

  void publish(const Publisher & pub, const PointCloud & points, const std_msgs::msg::Header & h)
  {
    Msg m;
    pcl::toROSMsg(points, m);
    m.header = h;
    pub->publish(m);
  }

  void compute(Clock::time_point start, const Matrix & world, const Matrix & base,
    const Matrix & installation, const Matrix & pose)
  {
    const auto ns = stamp(pending_->header);
    PointCloud input, local, ground;
    pcl::fromROSMsg(*pending_, input);
    auto aligned = pcl::make_shared<PointCloud>();
    for (const auto & p : input) {
      if (!pcl::isFinite(p)) {continue;}
      const Eigen::Vector3d xyz = p.getVector3fMap().cast<double>();
      const Eigen::Vector3d b = base * xyz;
      if (params_.insideBody(b)) {continue;}
      // 和原分割器一致，原点在 LiDAR，轴与 base_link 平行。
      const Eigen::Vector3d q = b - installation.translation();
      if (q.head<2>().squaredNorm() >= params_.fit.r_max_square || b.z() > params_.max_height || b.z() < -.15) {continue;}
      const Eigen::Vector3d m = world * xyz;
      local.emplace_back(q.x(), q.y(), q.z());
      aligned->emplace_back(m.x(), m.y(), m.z());
    }
    if (aligned->empty()) {invalidate("empty_input"); return;}
    const auto pre = ms(start);
    Result a, b;
    double segmentation = 0.;
    if (variant_ != "linefit") {a = difference(aligned);}
    if (linefit_) {
      const auto begin = Clock::now();
      std::vector<int> labels;
      linefit_->segment(local, &labels);
      auto other = pcl::make_shared<PointCloud>();
      for (size_t i = 0; i < labels.size(); ++i) {
        (labels[i] == 1 ? ground : *other).push_back((*aligned)[i]);
      }
      segmentation = ms(begin);
      b = difference(other);
    }
    if (ms(arrival_) > timeout_ms_) {invalidate("processing_timeout"); return;}
    last_header_ = pending_->header;
    last_header_.frame_id = "map";
    const auto & selected = linefit_ ? b : a;
    if (planner_) {
      // 规划接收 map 点，保留 RViz 原有的雷达系白球和车体系投影接口。
      publish(planner_, *selected.points, last_header_);
      const Eigen::Matrix4f lidar_from_map = (pose * installation).inverse().matrix().cast<float>();
      PointCloud lidar_ground, lidar_hits;
      // PCL 1.12 的 transformPointCloud 在复制空点云时会用零宽度计算行数。
      if (!ground.empty()) {pcl::transformPointCloud(ground, lidar_ground, lidar_from_map);}
      if (!selected.points->empty()) {
        pcl::transformPointCloud(*selected.points, lidar_hits, lidar_from_map);
      }
      auto h = last_header_;
      h.frame_id = "livox_frame";
      outputs_->publish(lidar_ground, lidar_hits, installation, h);
    }
    publish(candidates_, *selected.points, last_header_);
    if (direct_) {publish(direct_, *a.points, last_header_);}
    if (ground_) {publish(ground_, ground, last_header_);}
    last_valid_ = Clock::now();
    last_pose_ = pose;
    last_stamp_ = ns;
    pending_.reset();
    state("valid");
    if (csv_.is_open()) {
      csv_ << ns << ',' << pose.translation().x() << ',' << pose.translation().y() << ','
           << std::atan2(pose(1, 0), pose(0, 0)) << ',' << local.size() << ',' << ground.size()
           << ',' << a.points->size() << ',' << a.clusters << ',' << b.points->size()
           << ',' << b.clusters << ',' << std::chrono::duration<double, std::milli>(start - arrival_).count()
           << ',' << pre << ',' << a.query << ',' << segmentation << ',' << b.query << ','
           << pre + a.total << ',' << pre + segmentation + b.total << ',' << ms(start)
           << ',' << dropped_ << '\n';
    }
  }

  tf2::BufferCore tf_;
  tf2_ros::TransformListener listener_;
  rclcpp::Subscription<Msg>::SharedPtr input_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  rclcpp::Subscription<Pose>::SharedPtr alignment_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  Publisher background_, ground_, direct_, candidates_, planner_;
  rclcpp::TimerBase::SharedPtr timer_;
  pcl::search::KdTree<Point>::Ptr tree_;
  std::unique_ptr<GroundSegmentation> linefit_;
  std::unique_ptr<dynamic_obstacles::ObservationPublisher> outputs_;
  double distance_, tolerance_, jump_m_, jump_rad_, timeout_ms_;
  int min_points_;
  const dynamic_obstacles::Parameters params_;
  std::string variant_, state_;
  std::ofstream csv_;
  std_msgs::msg::Header last_header_;
  Msg::ConstSharedPtr pending_;
  Pose::SharedPtr expected_;
  Odom::SharedPtr odom_sample_;
  bool synced_ = false;
  Matrix last_pose_ = Matrix::Identity();
  int64_t last_stamp_ = 0, reset_stamp_ = 0;
  size_t dropped_ = 0;
  Clock::time_point arrival_, first_pending_, last_valid_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Difference>());
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(rclcpp::get_logger("map_difference"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
