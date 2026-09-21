#ifndef VCC_DESC_RING_PLUS_PLUS_H
#define VCC_DESC_RING_PLUS_PLUS_H

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <limits>
#include <cstddef>
#include <vector>

struct RingPlusPlusConfig {
  int num_rings = 40;
  int candidate_num = 10;
  int exclude_recent = 100;
  double max_radius = 80.0;
  double lidar_height = 2.0;
  double distance_threshold = 0.25;
};

struct RingPlusPlusMatch {
  int frame_id = -1;
  double distance = std::numeric_limits<double>::infinity();
  bool detected() const { return frame_id >= 0; }
  double similarity() const { return detected() ? 1.0 - distance : 0.0; }
};

// Ring++ is a compact, rotation-invariant radial descriptor. Each ring stores
// mean height, height variance and point density, normalized before matching.
class RingPlusPlusManager {
 public:
  explicit RingPlusPlusManager(const RingPlusPlusConfig &config);
  Eigen::VectorXd makeDescriptor(
      const pcl::PointCloud<pcl::PointXYZI> &cloud) const;
  RingPlusPlusMatch detectLoop(const Eigen::VectorXd &query,
                               int query_frame_id) const;
  void addDescriptor(int frame_id, const Eigen::VectorXd &descriptor);
  std::size_t size() const { return descriptors_.size(); }

 private:
  RingPlusPlusConfig config_;
  std::vector<int> frame_ids_;
  std::vector<Eigen::VectorXd> descriptors_;
};

#endif
