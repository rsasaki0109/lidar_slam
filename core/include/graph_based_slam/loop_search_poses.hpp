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
//    copyright notice, this list of conditions and the following disclaimer
//    in the documentation and/or other materials provided with the
//    distribution.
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

#ifndef GRAPH_BASED_SLAM__LOOP_SEARCH_POSES_HPP_
#define GRAPH_BASED_SLAM__LOOP_SEARCH_POSES_HPP_

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include "graph_based_slam/backend_core.hpp"
#include "graph_based_slam/loop_edge_set.hpp"
#include "graph_based_slam/pose_graph_optimization.hpp"

namespace graphslam
{

// The poses a loop search works on when loop_search_from_optimized_poses is on: those of the
// latest pose-graph optimization, carried on by the odometry for the submaps after it. The
// odometry of a drive that comes back on its own road ends up tens of metres away from the first
// pass, out of the search range, although the loops found so far have already tied the two passes
// together. Before the first optimization the poses stay as they are.
class LoopSearchPoses
{
public:
  // The optimized poses of submaps 0 .. n-1. fixed_first false: the graph was free to move as a
  // whole and settled on its anchors (GNSS yaw alignment).
  void update(std::vector<Eigen::Isometry3d> optimized, bool fixed_first = true)
  {
    optimized_ = std::move(optimized);
    fixed_first_ = fixed_first;
  }

  // Turns the odometry poses of `submaps` into the poses to search on.
  void apply(std::vector<backend_core::SubmapMeta> & submaps) const
  {
    const std::size_t solved = std::min(optimized_.size(), submaps.size());
    if (solved == 0U) {
      return;
    }
    const Eigen::Isometry3d last_odometry(submaps[solved - 1U].pose.matrix());
    const Eigen::Isometry3d map_from_odom = optimized_[solved - 1U] * last_odometry.inverse();
    for (std::size_t i = 0; i < submaps.size(); ++i) {
      const Eigen::Isometry3d pose = i < solved ?
        optimized_[i] : map_from_odom * Eigen::Isometry3d(submaps[i].pose.matrix());
      submaps[i].pose = Eigen::Affine3d(pose.matrix());
    }
  }

  // Starts the next optimization from those poses instead of the odometry's. The first submap
  // stays where it is, unless both graphs are free to move as a whole: then the poses are already
  // where the anchors want them. False (and nothing changed) before the first optimization.
  bool startFrom(std::vector<pose_graph::SubmapNode> & nodes, bool fixed_first = true) const
  {
    const std::size_t solved = std::min(optimized_.size(), nodes.size());
    if (solved == 0U) {
      return false;
    }
    const bool settled = !fixed_first && !fixed_first_;
    const Eigen::Isometry3d map_from_solution = settled ?
      Eigen::Isometry3d::Identity() : nodes[0].pose * optimized_[0].inverse();
    const Eigen::Isometry3d map_from_odom =
      map_from_solution * optimized_[solved - 1U] * nodes[solved - 1U].pose.inverse();
    for (std::size_t i = 0; i < nodes.size(); ++i) {
      nodes[i].has_estimate = true;
      nodes[i].estimate = i < solved ?
        map_from_solution * optimized_[i] : map_from_odom * nodes[i].pose;
    }
    if (!settled) {
      nodes[0].estimate = nodes[0].pose;
    }
    return true;
  }

private:
  std::vector<Eigen::Isometry3d> optimized_;
  bool fixed_first_ {true};
};

// The loops with one of the latest `count` (by their later submap) left out, one set per loop left
// out, the latest first. Should that loop be a wrong one, these are the loops to search from.
inline std::vector<std::vector<backend_core::LoopEdgeSet::Edge>> withoutOneOfTheLatest(
  const std::vector<backend_core::LoopEdgeSet::Edge> & edges, std::size_t count)
{
  std::vector<std::size_t> order(edges.size());
  for (std::size_t i = 0; i < order.size(); ++i) {
    order[i] = i;
  }
  std::stable_sort(
    order.begin(), order.end(), [&edges](std::size_t a, std::size_t b) {
      return edges[a].pair_id.second > edges[b].pair_id.second;
    });
  std::vector<std::vector<backend_core::LoopEdgeSet::Edge>> sets;
  for (std::size_t k = 0; k < std::min(count, order.size()); ++k) {
    sets.push_back(edges);
    sets.back().erase(sets.back().begin() + static_cast<std::ptrdiff_t>(order[k]));
  }
  return sets;
}

}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__LOOP_SEARCH_POSES_HPP_
