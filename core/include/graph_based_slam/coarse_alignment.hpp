// Copyright 2026 Sasaki
// All rights reserved.
//
// Software License Agreement (BSD 2-Clause Simplified License)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above
//    copyright notice, this list of conditions and the following
//    disclaimer in the documentation and/or other materials provided
//    with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
// ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef GRAPH_BASED_SLAM__COARSE_ALIGNMENT_HPP_
#define GRAPH_BASED_SLAM__COARSE_ALIGNMENT_HPP_

// Where one cloud lies on another when their poses are off by more than a
// registration can correct (GICP finds the nearest local minimum, a few metres
// away at most). Both clouds become maps of upright things seen from above, and
// every shift within the search range is tried. A place without a clear answer,
// such as an open road, gives none.

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include <Eigen/Core>  // NOLINT(build/include_order)
#include <Eigen/Geometry>  // NOLINT(build/include_order)

namespace graphslam
{
namespace coarse_alignment
{

struct Config
{
  double search_range_m {20.0};
  double cell_size_m {1.0};
  double yaw_range_deg {4.0};
  double yaw_step_deg {1.0};
  // A cell counts as upright when its points fill this many 1 m height bins.
  int min_height_bins {3};
  double min_score {0.7};
  // Best score elsewhere (more than 3 cells away) over the best score.
  double max_second_ratio {0.8};
};

struct Result
{
  bool found {false};
  // Moves the source onto the target, in the frame both clouds are in.
  Eigen::Matrix4f correction {Eigen::Matrix4f::Identity()};
  double score {0.0};
  double second_ratio {1.0};
};

namespace detail
{

// Cells (column, row) of the upright things around origin, sorted.
inline std::vector<std::pair<int, int>> uprightCells(
  const pcl::PointCloud<pcl::PointXYZI> & cloud, const Eigen::Vector3d & origin, double yaw_rad,
  double half_width_m, const Config & config)
{
  constexpr int kLowestM = -3;
  constexpr int kHeightBins = 16;
  const int half = static_cast<int>(std::ceil(half_width_m / config.cell_size_m));
  const int width = 2 * half;
  std::vector<std::uint16_t> bins(static_cast<std::size_t>(width) * width, 0);
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  for (const auto & point : cloud.points) {
    const double x = point.x - origin.x();
    const double y = point.y - origin.y();
    const double z = point.z - origin.z();
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }
    const double column = std::floor((c * x - s * y) / config.cell_size_m) + half;
    const double row = std::floor((s * x + c * y) / config.cell_size_m) + half;
    const double bin = std::floor(z) - kLowestM;
    if (column < 0 || column >= width || row < 0 || row >= width || bin < 0 ||
      bin >= kHeightBins)
    {
      continue;
    }
    bins[static_cast<std::size_t>(row) * width + static_cast<std::size_t>(column)] |=
      static_cast<std::uint16_t>(1U << static_cast<unsigned>(bin));
  }
  std::vector<std::pair<int, int>> cells;
  for (int row = 0; row < width; ++row) {
    for (int column = 0; column < width; ++column) {
      unsigned mask = bins[static_cast<std::size_t>(row) * width + column];
      int count = 0;
      for (; mask != 0U; mask &= mask - 1U) {
        ++count;
      }
      if (count >= config.min_height_bins) {
        cells.emplace_back(column - half, row - half);
      }
    }
  }
  return cells;
}

// The cells of the source are compared up to this far from it, and need to be this many.
constexpr double kSourceHalfWidthM = 60.0;
constexpr std::size_t kMinSourceCells = 50;

// A width x width map centred on map_origin: 2 on an upright cell of cloud, 1 next to one.
inline std::vector<std::uint8_t> uprightMap(
  const pcl::PointCloud<pcl::PointXYZI> & cloud, const Eigen::Vector3d & map_origin, int half,
  const Config & config)
{
  const int width = 2 * half;
  std::vector<std::uint8_t> map(static_cast<std::size_t>(width) * width, 0);
  for (const auto & cell :
    uprightCells(cloud, map_origin, 0.0, half * config.cell_size_m, config))
  {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int column = cell.first + half + dx;
        const int row = cell.second + half + dy;
        if (column < 0 || column >= width || row < 0 || row >= width) {
          continue;
        }
        std::uint8_t & value = map[static_cast<std::size_t>(row) * width + column];
        value = std::max<std::uint8_t>(value, dx == 0 && dy == 0 ? 2 : 1);
      }
    }
  }
  return map;
}

}  // namespace detail

// How much of the upright things around the source stands on upright things of the target, 0 to 1,
// for two clouds that are already aligned: 1 for a cell on a cell, 0.5 for one next to one.
// The ground fits anywhere; walls, trees and poles fit only at the right place. NaN where too few
// things stand upright to tell.
inline double uprightOverlap(
  const pcl::PointCloud<pcl::PointXYZI> & aligned_source, const Eigen::Vector3d & source_origin,
  const pcl::PointCloud<pcl::PointXYZI> & target, const Config & config = Config())
{
  const int source_half =
    static_cast<int>(std::ceil(detail::kSourceHalfWidthM / config.cell_size_m));
  const int half = source_half + 1;
  const auto cells = detail::uprightCells(
    aligned_source, source_origin, 0.0, detail::kSourceHalfWidthM, config);
  if (cells.size() < detail::kMinSourceCells) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const std::vector<std::uint8_t> map = detail::uprightMap(target, source_origin, half, config);
  std::size_t sum = 0;
  for (const auto & cell : cells) {
    sum += map[static_cast<std::size_t>(cell.second + half) * (2 * half) +
        static_cast<std::size_t>(cell.first + half)];
  }
  return static_cast<double>(sum) / (2.0 * static_cast<double>(cells.size()));
}

// source_origin and target_origin: where the sensor was. The height of the source is taken over
// from the target, as a robot passes a place at the same height above the ground.
inline Result align(
  const pcl::PointCloud<pcl::PointXYZI> & source, const Eigen::Vector3d & source_origin,
  const pcl::PointCloud<pcl::PointXYZI> & target, const Eigen::Vector3d & target_origin,
  const Config & config = Config())
{
  using detail::kMinSourceCells;
  using detail::kSourceHalfWidthM;
  Result result;
  const int range = static_cast<int>(std::floor(config.search_range_m / config.cell_size_m));
  if (range < 1 || config.cell_size_m <= 0.0 || config.yaw_step_deg <= 0.0) {
    return result;
  }
  // The target as a map around the source.
  const int source_half =
    static_cast<int>(std::ceil(kSourceHalfWidthM / config.cell_size_m));
  const int half = source_half + range + 1;
  const int width = 2 * half;
  const Eigen::Vector3d map_origin(source_origin.x(), source_origin.y(), target_origin.z());
  const std::vector<std::uint8_t> map = detail::uprightMap(target, map_origin, half, config);

  const int side = 2 * range + 1;
  std::vector<std::uint32_t> best_sums;
  double best_yaw = 0.0;
  std::size_t best_index = 0;
  const int yaw_steps = static_cast<int>(std::floor(config.yaw_range_deg / config.yaw_step_deg));
  for (int yaw_step = -yaw_steps; yaw_step <= yaw_steps; ++yaw_step) {
    const double yaw = yaw_step * config.yaw_step_deg * M_PI / 180.0;
    const auto cells =
      detail::uprightCells(source, source_origin, yaw, kSourceHalfWidthM, config);
    if (cells.size() < kMinSourceCells) {
      continue;
    }
    std::vector<std::uint32_t> sums(static_cast<std::size_t>(side) * side, 0);
    for (const auto & cell : cells) {
      for (int dy = 0; dy < side; ++dy) {
        const std::uint8_t * values = map.data() +
          static_cast<std::size_t>(cell.second + half + dy - range) * width +
          static_cast<std::size_t>(cell.first + half - range);
        std::uint32_t * row_sums = sums.data() + static_cast<std::size_t>(dy) * side;
        for (int dx = 0; dx < side; ++dx) {
          row_sums[dx] += values[dx];
        }
      }
    }
    const std::size_t index = static_cast<std::size_t>(
      std::max_element(sums.begin(), sums.end()) - sums.begin());
    const double score = sums[index] / (2.0 * static_cast<double>(cells.size()));
    if (score > result.score) {
      result.score = score;
      best_yaw = yaw;
      best_index = index;
      best_sums.swap(sums);
    }
  }
  if (best_sums.empty()) {
    return result;
  }
  const int best_dx = static_cast<int>(best_index % side) - range;
  const int best_dy = static_cast<int>(best_index / side) - range;
  std::uint32_t second = 0;
  for (int dy = -range; dy <= range; ++dy) {
    for (int dx = -range; dx <= range; ++dx) {
      if (std::abs(dx - best_dx) > 3 || std::abs(dy - best_dy) > 3) {
        second = std::max(
          second, best_sums[static_cast<std::size_t>(dy + range) * side + (dx + range)]);
      }
    }
  }
  result.second_ratio = second / static_cast<double>(best_sums[best_index]);
  const Eigen::Vector3d shift(
    best_dx * config.cell_size_m, best_dy * config.cell_size_m,
    target_origin.z() - source_origin.z());
  const Eigen::Isometry3d correction = Eigen::Translation3d(source_origin + shift) *
    Eigen::AngleAxisd(best_yaw, Eigen::Vector3d::UnitZ()) * Eigen::Translation3d(-source_origin);
  result.correction = correction.matrix().cast<float>();
  result.found =
    result.score >= config.min_score && result.second_ratio <= config.max_second_ratio;
  return result;
}

}  // namespace coarse_alignment
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__COARSE_ALIGNMENT_HPP_
