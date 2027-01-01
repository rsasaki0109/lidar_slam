// Copyright 2027 Sasaki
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

#ifndef GRAPH_BASED_SLAM__KEYFRAME_ICP_LOOP_HPP_
#define GRAPH_BASED_SLAM__KEYFRAME_ICP_LOOP_HPP_

// The loop rule LIO-SAM publishes, on whole clouds instead of its features: one keyframe is
// registered by point-to-point ICP against the map of many submaps around the place it came back
// to, and the loop is accepted by the mean squared distance of all its points to that map. The
// wide map is what makes the plain fitness usable: a point without a counterpart is rare when the
// street is known for 25 submaps to either side.
//
// Deterministic: no threads, no random numbers.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include <Eigen/Core>  // NOLINT(build/include_order)
#include <Eigen/Geometry>  // NOLINT(build/include_order)

#include <pcl/kdtree/kdtree_flann.h>  // NOLINT(build/include_order)
#include <pcl/point_cloud.h>  // NOLINT(build/include_order)
#include <pcl/point_types.h>  // NOLINT(build/include_order)

namespace graphslam
{
namespace keyframe_icp_loop
{

struct Config
{
  int submaps_each_side {25};
  double voxel_m {0.2};
  double max_correspondence_m {30.0};
  int max_iterations {100};
  double convergence {1e-6};  // change of the matched share and of the RMSE [m]
  double max_fitness {0.3};   // m^2
};

using Points = std::vector<Eigen::Vector3d>;

struct Result
{
  bool accepted {false};
  // Moves the keyframe from its stored pose onto the map, in the world frame.
  Eigen::Isometry3d correction {Eigen::Isometry3d::Identity()};
  double fitness {std::numeric_limits<double>::infinity()};  // m^2, over all its points
  int iterations {0};
};

// The mean point of every voxel, in the order of the voxels.
inline Points voxelMeans(const Points & points, double size)
{
  std::vector<std::pair<std::array<std::int64_t, 3>, std::size_t>> cells;
  cells.reserve(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (points[i].allFinite()) {
      std::array<std::int64_t, 3> cell;
      for (int k = 0; k < 3; ++k) {
        cell[static_cast<std::size_t>(k)] =
          static_cast<std::int64_t>(std::floor(points[i][k] / size));
      }
      cells.emplace_back(cell, i);
    }
  }
  std::sort(cells.begin(), cells.end());
  Points means;
  for (std::size_t i = 0; i < cells.size(); ) {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    const std::size_t first = i;
    for (; i < cells.size() && cells[i].first == cells[first].first; ++i) {
      sum += points[cells[i].second];
    }
    means.push_back(sum / static_cast<double>(i - first));
  }
  return means;
}

// Both in the world frame, at the stored poses.
inline Result closeLoop(
  const Points & keyframe, const Points & map, const Config & config = Config())
{
  Result result;
  const Points source = voxelMeans(keyframe, config.voxel_m);
  const Points target = voxelMeans(map, config.voxel_m);
  if (source.size() < 3U || target.size() < 3U) {
    return result;
  }
  // The tree is in single precision: keep the numbers small.
  const Eigen::Vector3d origin = target.front();
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  cloud->reserve(target.size());
  for (const auto & point : target) {
    const Eigen::Vector3f p = (point - origin).cast<float>();
    cloud->push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
  }
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(cloud);
  const auto count = static_cast<Eigen::Index>(source.size());
  Eigen::Matrix3Xd start(3, count);
  for (Eigen::Index i = 0; i < count; ++i) {
    start.col(i) = source[static_cast<std::size_t>(i)] - origin;
  }

  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  const double reach = config.max_correspondence_m * config.max_correspondence_m;
  Eigen::Matrix3Xd from(3, count), to(3, count);
  Eigen::Index matched = 0;
  double squared = 0.0;      // of the matched points
  double all_squared = 0.0;  // of all points
  std::vector<int> index(1);
  std::vector<float> distance(1);
  const auto match = [&]() {
      matched = 0;
      squared = all_squared = 0.0;
      for (Eigen::Index i = 0; i < count; ++i) {
        const Eigen::Vector3d p = pose * Eigen::Vector3d(start.col(i));
        tree.nearestKSearch(
          pcl::PointXYZ(
            static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())),
          1, index, distance);
        const Eigen::Vector3d q = target[static_cast<std::size_t>(index[0])] - origin;
        const double d = (q - p).squaredNorm();
        all_squared += d;
        if (d < reach) {
          from.col(matched) = p;
          to.col(matched) = q;
          squared += d;
          ++matched;
        }
      }
    };
  const auto share = [&]() {return static_cast<double>(matched) / static_cast<double>(count);};
  const auto rmse = [&]() {
      return matched > 0 ? std::sqrt(squared / static_cast<double>(matched)) : 0.0;
    };

  match();
  while (result.iterations < config.max_iterations && matched >= 3) {
    const double last_share = share();
    const double last_rmse = rmse();
    const Eigen::Matrix4d step =
      Eigen::umeyama(from.leftCols(matched), to.leftCols(matched), false);
    pose = Eigen::Isometry3d(step) * pose;
    ++result.iterations;
    match();
    if (std::abs(share() - last_share) < config.convergence &&
      std::abs(rmse() - last_rmse) < config.convergence)
    {
      break;
    }
  }
  result.fitness = all_squared / static_cast<double>(count);
  result.correction = Eigen::Translation3d(origin) * pose * Eigen::Translation3d(-origin);
  result.accepted = matched >= 3 && result.correction.matrix().allFinite() &&
    result.fitness <= config.max_fitness;
  return result;
}

}  // namespace keyframe_icp_loop
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__KEYFRAME_ICP_LOOP_HPP_
