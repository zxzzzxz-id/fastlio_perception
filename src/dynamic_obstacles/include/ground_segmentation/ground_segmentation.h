#ifndef GROUND_SEGMENTATION_H_
#define GROUND_SEGMENTATION_H_

#include <utility>
#include <vector>

#include "ground_segmentation/segment.h"

struct GroundSegmentationParams {
  // 米制距离，拟合误差和搜索半径在算法内部使用平方值。
  double r_max_square = 11.0 * 11.0;
  /** @brief 指定雷达原点离地高度（米）。 */
  explicit GroundSegmentationParams(double height) : sensor_height(height) {}
  double sensor_height;
  double max_dist_to_line = 0.10;
  int n_bins = 120;
  int n_segments = 360;
  int n_threads = 4;
  double min_slope = -0.4;
  double max_slope = 0.4;
  double max_error_square = 0.05 * 0.05;
  double long_threshold = 1.0;
  double max_long_height = 0.1;
  double max_start_height = 0.5;
  double line_search_angle = 0.8;  // rad
};

typedef pcl::PointCloud<pcl::PointXYZ> PointCloud;

class GroundSegmentation {

  const GroundSegmentationParams params_;

  // Access with segments_[segment][bin].
  std::vector<Segment> segments_;

  // Bin index of every point.
  std::vector<std::pair<int, int> > bin_index_;

  // 2D coordinates (d, z) of every point in its respective segment.
  std::vector<Bin::MinZPoint> segment_coordinates_;

  void assignCluster(std::vector<int>* segmentation);

  void assignClusterThread(const unsigned int& start_index,
                           const unsigned int& end_index,
                           std::vector<int>* segmentation);

  void insertPoints(const PointCloud& cloud);

  void insertionThread(const PointCloud& cloud,
                       const size_t start_index,
                       const size_t end_index);

  void fitLines();
  void lineFitThread(unsigned int start_index, unsigned int end_index);
  void resetSegments();

public:

  explicit GroundSegmentation(const GroundSegmentationParams& params);

  void segment(const PointCloud& cloud, std::vector<int>* segmentation);

};

#endif // GROUND_SEGMENTATION_H_
