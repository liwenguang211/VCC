#include "include/Logg3D.h"

#include <algorithm>
#include <cstdio>
#include <cmath>
#include <boost/filesystem.hpp>
#include <fstream>
#include <limits>
#include <stdexcept>

namespace fs = boost::filesystem;

Logg3DManager::Logg3DManager(const Logg3DConfig &config) : config_(config) {
  if (config_.descriptor_dir.empty() || config_.candidate_num <= 0 ||
      config_.exclude_recent < 0 || config_.distance_threshold <= 0.0) {
    throw std::invalid_argument("invalid LoGG3D adapter configuration");
  }
  if (!fs::is_directory(config_.descriptor_dir)) {
    throw std::runtime_error("LoGG3D descriptor directory does not exist: " +
                             config_.descriptor_dir);
  }
}

Eigen::VectorXd Logg3DManager::loadDescriptor(int frame_id) const {
  char filename[32];
  std::snprintf(filename, sizeof(filename), "%06d.txt", frame_id);
  const fs::path path = fs::path(config_.descriptor_dir) / filename;
  std::ifstream input(path);
  if (!input.is_open()) {
    throw std::runtime_error("missing LoGG3D descriptor: " + path.string());
  }

  std::vector<double> values;
  double value = 0.0;
  while (input >> value) {
    if (!std::isfinite(value)) {
      throw std::runtime_error("non-finite value in LoGG3D descriptor: " +
                               path.string());
    }
    values.push_back(value);
  }
  if (values.empty() ||
      (config_.descriptor_dim > 0 &&
       static_cast<int>(values.size()) != config_.descriptor_dim)) {
    throw std::runtime_error("unexpected LoGG3D descriptor dimension: " +
                             path.string());
  }
  Eigen::VectorXd descriptor(values.size());
  for (std::size_t i = 0; i < values.size(); ++i) {
    descriptor(static_cast<Eigen::Index>(i)) = values[i];
  }
  if (descriptor.norm() <= 1e-12) {
    throw std::runtime_error("zero LoGG3D descriptor: " + path.string());
  }
  return descriptor.normalized();
}

Logg3DMatch Logg3DManager::detectLoop(const Eigen::VectorXd &query,
                                      int query_frame_id) const {
  Logg3DMatch result;
  if (query.size() == 0) {
    return result;
  }
  const Eigen::VectorXd normalized_query = query.normalized();
  std::vector<std::pair<double, std::size_t>> candidates;
  for (std::size_t i = 0; i < descriptors_.size(); ++i) {
    if (query_frame_id - frame_ids_[i] <= config_.exclude_recent) {
      continue;
    }
    if (descriptors_[i].size() != normalized_query.size()) {
      continue;
    }
    const double cosine = normalized_query.dot(descriptors_[i]);
    candidates.emplace_back(1.0 - cosine, i);
  }
  if (candidates.empty()) {
    return result;
  }
  const std::size_t count = std::min(
      candidates.size(), static_cast<std::size_t>(config_.candidate_num));
  std::partial_sort(candidates.begin(), candidates.begin() + count,
                    candidates.end());
  const auto best = candidates.front();
  if (best.first <= config_.distance_threshold) {
    result.frame_id = frame_ids_[best.second];
    result.distance = best.first;
  }
  return result;
}

void Logg3DManager::addDescriptor(int frame_id,
                                  const Eigen::VectorXd &descriptor) {
  if (descriptor.size() == 0) {
    throw std::invalid_argument("empty LoGG3D descriptor");
  }
  if (config_.descriptor_dim > 0 &&
      descriptor.size() != config_.descriptor_dim) {
    throw std::invalid_argument("LoGG3D descriptor dimension mismatch");
  }
  frame_ids_.push_back(frame_id);
  descriptors_.push_back(descriptor.normalized());
}
