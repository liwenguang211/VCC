#ifndef VCC_DESC_LOGG3D_H
#define VCC_DESC_LOGG3D_H

#include <Eigen/Core>

#include <string>
#include <vector>

struct Logg3DConfig {
  std::string descriptor_dir;
  int descriptor_dim = 0;
  int candidate_num = 10;
  int exclude_recent = 100;
  double distance_threshold = 0.35;
};

struct Logg3DMatch {
  int frame_id = -1;
  double distance = 0.0;
  bool detected() const { return frame_id >= 0; }
  double similarity() const { return detected() ? 1.0 - distance : 0.0; }
};

// Adapter for descriptors exported by the official LoGG3D inference code.
// Each file is whitespace-separated floating point values, one descriptor per
// keyframe, named 000000.txt, 000001.txt, ... . This keeps the ROS node free
// from a Python/PyTorch ABI while preserving the trained LoGG3D representation.
class Logg3DManager {
 public:
  explicit Logg3DManager(const Logg3DConfig &config);

  Eigen::VectorXd loadDescriptor(int frame_id) const;
  Logg3DMatch detectLoop(const Eigen::VectorXd &query,
                         int query_frame_id) const;
  void addDescriptor(int frame_id, const Eigen::VectorXd &descriptor);

 private:
  Logg3DConfig config_;
  std::vector<int> frame_ids_;
  std::vector<Eigen::VectorXd> descriptors_;
};

#endif
