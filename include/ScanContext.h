#ifndef VCC_DESC_SCAN_CONTEXT_H
#define VCC_DESC_SCAN_CONTEXT_H

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <limits>
#include <utility>
#include <vector>

struct ScanContextConfig {
  int num_rings = 20;
  int num_sectors = 60;
  int candidate_num = 10;
  int exclude_recent = 100;
  double max_radius = 80.0;
  double lidar_height = 2.0;
  double distance_threshold = 0.15;
};

struct ScanContextMatch {
  int frame_id = -1;
  double distance = std::numeric_limits<double>::infinity();
  int sector_shift = 0;

  bool detected() const { return frame_id >= 0; }
  double similarity() const { return detected() ? 1.0 - distance : 0.0; }
};

// Minimal Scan Context implementation for offline keyframe loop retrieval.
// Descriptors are built in each keyframe's local LiDAR frame, so a cyclic
// sector shift handles heading changes without requiring a ring field.
class ScanContextManager {
 public:
  explicit ScanContextManager(const ScanContextConfig &config);

  Eigen::MatrixXd makeDescriptor(
      const pcl::PointCloud<pcl::PointXYZI> &cloud) const;
  ScanContextMatch detectLoop(const Eigen::MatrixXd &query,
                              int query_frame_id) const;
  void addDescriptor(int frame_id, const Eigen::MatrixXd &descriptor);
  std::size_t size() const { return descriptors_.size(); }

 private:
  Eigen::VectorXd makeRingKey(const Eigen::MatrixXd &descriptor) const;
  std::pair<double, int> alignedDistance(
      const Eigen::MatrixXd &query,
      const Eigen::MatrixXd &candidate) const;

  ScanContextConfig config_;
  std::vector<int> frame_ids_;
  std::vector<Eigen::MatrixXd> descriptors_;
  std::vector<Eigen::VectorXd> ring_keys_;
};

#endif
