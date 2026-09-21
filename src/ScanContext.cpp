#include "include/ScanContext.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
constexpr double kPi = 3.14159265358979323846;
}

ScanContextManager::ScanContextManager(const ScanContextConfig &config)
    : config_(config) {
  if (config_.num_rings <= 0 || config_.num_sectors <= 0 ||
      config_.candidate_num <= 0 || config_.exclude_recent < 0 ||
      config_.max_radius <= 0.0 || config_.distance_threshold < 0.0) {
    throw std::invalid_argument("invalid Scan Context configuration");
  }
}

Eigen::MatrixXd ScanContextManager::makeDescriptor(
    const pcl::PointCloud<pcl::PointXYZI> &cloud) const {
  Eigen::MatrixXd descriptor =
      Eigen::MatrixXd::Zero(config_.num_rings, config_.num_sectors);

  for (const auto &point : cloud.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      continue;
    }
    const double radius = std::hypot(point.x, point.y);
    if (radius <= 0.0 || radius > config_.max_radius) {
      continue;
    }

    const int ring = std::min(
        config_.num_rings - 1,
        static_cast<int>(radius / config_.max_radius * config_.num_rings));
    double azimuth = std::atan2(point.y, point.x);
    if (azimuth < 0.0) {
      azimuth += 2.0 * kPi;
    }
    const int sector = std::min(
        config_.num_sectors - 1,
        static_cast<int>(azimuth / (2.0 * kPi) * config_.num_sectors));
    const double height = std::max(0.0, point.z + config_.lidar_height);
    descriptor(ring, sector) = std::max(descriptor(ring, sector), height);
  }
  return descriptor;
}

Eigen::VectorXd ScanContextManager::makeRingKey(
    const Eigen::MatrixXd &descriptor) const {
  return descriptor.rowwise().mean();
}

std::pair<double, int> ScanContextManager::alignedDistance(
    const Eigen::MatrixXd &query,
    const Eigen::MatrixXd &candidate) const {
  double best_distance = std::numeric_limits<double>::infinity();
  int best_shift = 0;

  for (int shift = 0; shift < config_.num_sectors; ++shift) {
    double cosine_sum = 0.0;
    int valid_columns = 0;
    for (int col = 0; col < config_.num_sectors; ++col) {
      const int candidate_col = (col + shift) % config_.num_sectors;
      const auto query_column = query.col(col);
      const auto candidate_column = candidate.col(candidate_col);
      const double denominator = query_column.norm() * candidate_column.norm();
      if (denominator <= 1e-12) {
        continue;
      }
      cosine_sum += query_column.dot(candidate_column) / denominator;
      ++valid_columns;
    }
    if (valid_columns == 0) {
      continue;
    }
    const double distance = 1.0 - cosine_sum / valid_columns;
    if (distance < best_distance) {
      best_distance = distance;
      best_shift = shift;
    }
  }
  return {best_distance, best_shift};
}

ScanContextMatch ScanContextManager::detectLoop(
    const Eigen::MatrixXd &query, int query_frame_id) const {
  ScanContextMatch result;
  if (descriptors_.empty()) {
    return result;
  }

  const Eigen::VectorXd query_key = makeRingKey(query);
  std::vector<std::pair<double, std::size_t>> candidates;
  candidates.reserve(descriptors_.size());
  for (std::size_t i = 0; i < descriptors_.size(); ++i) {
    if (query_frame_id - frame_ids_[i] <= config_.exclude_recent) {
      continue;
    }
    candidates.emplace_back((query_key - ring_keys_[i]).norm(), i);
  }
  if (candidates.empty()) {
    return result;
  }

  const std::size_t count = std::min(
      candidates.size(), static_cast<std::size_t>(config_.candidate_num));
  std::partial_sort(candidates.begin(), candidates.begin() + count,
                    candidates.end());

  for (std::size_t rank = 0; rank < count; ++rank) {
    const std::size_t index = candidates[rank].second;
    const auto distance_and_shift = alignedDistance(query, descriptors_[index]);
    if (distance_and_shift.first < result.distance) {
      result.frame_id = frame_ids_[index];
      result.distance = distance_and_shift.first;
      result.sector_shift = distance_and_shift.second;
    }
  }
  if (result.distance > config_.distance_threshold) {
    return ScanContextMatch();
  }
  return result;
}

void ScanContextManager::addDescriptor(
    int frame_id, const Eigen::MatrixXd &descriptor) {
  if (descriptor.rows() != config_.num_rings ||
      descriptor.cols() != config_.num_sectors) {
    throw std::invalid_argument("unexpected Scan Context descriptor shape");
  }
  frame_ids_.push_back(frame_id);
  descriptors_.push_back(descriptor);
  ring_keys_.push_back(makeRingKey(descriptor));
}
