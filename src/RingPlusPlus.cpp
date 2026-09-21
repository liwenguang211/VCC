#include "include/RingPlusPlus.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
constexpr double kPi = 3.14159265358979323846;
}

RingPlusPlusManager::RingPlusPlusManager(const RingPlusPlusConfig &config)
    : config_(config) {
  if (config_.num_rings <= 0 || config_.candidate_num <= 0 ||
      config_.exclude_recent < 0 || config_.max_radius <= 0.0 ||
      config_.distance_threshold < 0.0) {
    throw std::invalid_argument("invalid Ring++ configuration");
  }
}

Eigen::VectorXd RingPlusPlusManager::makeDescriptor(
    const pcl::PointCloud<pcl::PointXYZI> &cloud) const {
  Eigen::VectorXd descriptor = Eigen::VectorXd::Zero(config_.num_rings * 3);
  std::vector<double> sum(config_.num_rings, 0.0);
  std::vector<double> sum_sq(config_.num_rings, 0.0);
  std::vector<double> count(config_.num_rings, 0.0);
  for (const auto &point : cloud.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) continue;
    const double radius = std::hypot(point.x, point.y);
    if (radius > config_.max_radius) continue;
    const int ring = std::min(config_.num_rings - 1,
        static_cast<int>(radius / config_.max_radius * config_.num_rings));
    const double height = std::max(0.0, static_cast<double>(point.z) +
                                             config_.lidar_height);
    sum[ring] += height;
    sum_sq[ring] += height * height;
    count[ring] += 1.0;
  }
  const double ring_area = kPi * config_.max_radius * config_.max_radius /
                           static_cast<double>(config_.num_rings);
  for (int i = 0; i < config_.num_rings; ++i) {
    const double mean = count[i] > 0.0 ? sum[i] / count[i] : 0.0;
    const double variance = count[i] > 0.0
        ? std::max(0.0, sum_sq[i] / count[i] - mean * mean) : 0.0;
    descriptor(i) = mean;
    descriptor(config_.num_rings + i) = std::sqrt(variance);
    descriptor(2 * config_.num_rings + i) =
        ring_area > 0.0 ? count[i] / ring_area : 0.0;
  }
  const double norm = descriptor.norm();
  return norm > 1e-12 ? descriptor / norm : descriptor;
}

RingPlusPlusMatch RingPlusPlusManager::detectLoop(
    const Eigen::VectorXd &query, int query_frame_id) const {
  RingPlusPlusMatch result;
  if (query.size() != config_.num_rings * 3) return result;
  std::vector<std::pair<double, std::size_t>> candidates;
  for (std::size_t i = 0; i < descriptors_.size(); ++i) {
    if (query_frame_id - frame_ids_[i] <= config_.exclude_recent) continue;
    candidates.emplace_back((query - descriptors_[i]).norm(), i);
  }
  if (candidates.empty()) return result;
  const std::size_t count = std::min(candidates.size(),
                                     static_cast<std::size_t>(config_.candidate_num));
  std::partial_sort(candidates.begin(), candidates.begin() + count,
                    candidates.end());
  result.frame_id = candidates.front().second >= 0
      ? frame_ids_[candidates.front().second] : -1;
  result.distance = candidates.front().first;
  if (result.distance > config_.distance_threshold) return RingPlusPlusMatch();
  return result;
}

void RingPlusPlusManager::addDescriptor(int frame_id,
                                        const Eigen::VectorXd &descriptor) {
  if (descriptor.size() != config_.num_rings * 3)
    throw std::invalid_argument("unexpected Ring++ descriptor dimension");
  frame_ids_.push_back(frame_id);
  descriptors_.push_back(descriptor);
}
