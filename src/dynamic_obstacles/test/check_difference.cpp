#include <pcl/search/kdtree.h>
#include <pcl/segmentation/segment_differences.h>

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

// 半径 5 cm 的差分只应保留距先验原点 6 cm 的输入点。
int main()
{
  auto input = pcl::make_shared<Cloud>();
  auto target = pcl::make_shared<Cloud>();
  target->emplace_back(0.f, 0.f, 0.f);
  input->emplace_back(.04f, 0.f, 0.f);
  input->emplace_back(.06f, 0.f, 0.f);

  constexpr double distance_squared = .05 * .05;
  Cloud reference, cached;
  pcl::SegmentDifferences<pcl::PointXYZ> diff;
  diff.setInputCloud(input);
  diff.setTargetCloud(target);
  diff.setDistanceThreshold(distance_squared);
  diff.segment(reference);

  auto tree = pcl::make_shared<pcl::search::KdTree<pcl::PointXYZ>>(false);
  tree->setInputCloud(target);
  pcl::getPointCloudDifference(*input, distance_squared, tree, cached);
  if (reference.size() != 1 || reference.front().x != .06f || cached.size() != 1) {return 1;}
  return reference.front().getVector3fMap() == cached.front().getVector3fMap() ? 0 : 1;
}
