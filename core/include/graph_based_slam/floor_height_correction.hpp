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

#ifndef GRAPH_BASED_SLAM__FLOOR_HEIGHT_CORRECTION_HPP_
#define GRAPH_BASED_SLAM__FLOOR_HEIGHT_CORRECTION_HPP_

// Height changes the odometry missed, put back from an independent height (barometric_height.hpp).
//
// In a closed elevator cabin the LiDAR sees no motion, so the odometry leaves both floors at the
// same height and the map stacks them. The floors found on the independent heights
// (floor_segmentation.hpp) tell where that happened:
//  * Only a floor change is corrected, and only when the height change the odometry gives for it
//    is off by min_vertical_change or more. Within a floor, and on stairs the odometry followed,
//    the odometry's height stays as it is: a barometer's noise and drift do not enter the map.
//  * A new floor is placed by the measured height change (floor against floor, averaged over
//    plateau_travel_m on both sides).
//  * A floor visited before is placed on its earlier submaps, so the errors of the rides do not
//    add up: the median height difference of the whole stay, each submap against the horizontally
//    nearest earlier one within plateau_travel_m. The whole stay, because the odometry's height
//    can drift by a metre within it and its entrance alone would carry that to the rest. Without
//    such a pair the measured height change is used.
//
// Optionally (remove_climb) the climb within each stay is taken out first. A LiDAR mounted a
// fraction of a degree off, or a world frame that tilted with the robot, makes the odometry climb
// in proportion to the distance travelled; the same place then comes back at another height. The
// climb per metre is a least-squares fit over the pairs of submaps of one stay at the same place.
// The independent heights only tell the stays apart: their own slope is no use for this, their
// noise and drift over one stay are as large as the climb.
//
// The result is a height to add to each odometry pose before the pose-graph optimization. A pure
// function of the poses and heights: the same input gives the same correction.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include <Eigen/Core>  // NOLINT(build/include_order)

#include "graph_based_slam/floor_segmentation.hpp"

namespace graphslam
{
namespace floor_height_correction
{

struct HeightCorrection
{
  // Height to add to each pose [m]; as many as poses, all 0 when nothing was corrected.
  std::vector<double> offsets;
  // Floor changes whose height was corrected.
  int corrected_transitions{0};
  // Stays (plateaus between floor changes) whose climb was removed.
  int levelled_stays{0};
};

// Two submaps of a stay at the same place: nearest earlier one within this distance [m] ...
constexpr double kRevisitRadius = 2.0;
// ... and at least this much travel [m] before.
constexpr double kRevisitMinTravel = 20.0;
// Fewer pairs than this in a stay: its climb is left alone.
constexpr std::size_t kMinRevisits = 10U;

namespace detail
{

// Indices of `floor_ids[start]`'s stay from `start` in direction `step`, up to travel_m of
// horizontal travel, inside [first, last].
inline std::vector<int> window(
  const std::vector<Eigen::Vector3d> & positions, const std::vector<int> & floor_ids,
  int start, int step, int first, int last, double travel_m)
{
  std::vector<int> indices;
  double travel = 0.0;
  for (int i = start; i >= first && i <= last; i += step) {
    if (i != start) {
      const Eigen::Vector3d d = positions[i] - positions[i - step];
      travel += std::hypot(d.x(), d.y());
      if (travel > travel_m) {
        break;
      }
    }
    if (floor_ids[i] == floor_ids[start]) {
      indices.push_back(i);
    }
  }
  return indices;
}

template<typename Value>
double meanOver(const std::vector<int> & indices, const Value & value)
{
  double sum = 0.0;
  for (const int i : indices) {
    sum += value(i);
  }
  return indices.empty() ? 0.0 : sum / static_cast<double>(indices.size());
}

// Height the odometry gained per metre travelled over the submaps `stay` (ascending indices), from
// the places it came back to. `travel`: horizontal distance travelled up to each position. Submaps
// the independent heights put min_vertical_change / 2 or more apart are not the same place.
// False without enough such places.
inline bool climbRate(
  const std::vector<Eigen::Vector3d> & positions, const std::vector<double> & heights,
  const std::vector<double> & travel, const std::vector<int> & stay, double min_vertical_change,
  double & rate)
{
  double numerator = 0.0;
  double denominator = 0.0;
  std::size_t revisits = 0U;
  for (const int i : stay) {
    double nearest = kRevisitRadius;
    int match = -1;
    for (const int k : stay) {
      if (travel[i] - travel[k] < kRevisitMinTravel) {
        break;
      }
      const double distance =
        std::hypot(positions[i].x() - positions[k].x(), positions[i].y() - positions[k].y());
      if (distance < nearest && std::abs(heights[i] - heights[k]) < 0.5 * min_vertical_change) {
        nearest = distance;
        match = k;
      }
    }
    if (match >= 0) {
      const double between = travel[i] - travel[match];
      numerator += (positions[i].z() - positions[match].z()) * between;
      denominator += between * between;
      ++revisits;
    }
  }
  if (revisits < kMinRevisits) {
    return false;
  }
  rate = numerator / denominator;
  return true;
}

// Heights to add to each position so that no stay climbs; continuous, 0 at the first one. Returns
// the number of stays with a climb to remove.
inline int climbOffsets(
  const std::vector<Eigen::Vector3d> & positions, const std::vector<double> & heights,
  const floor_segmentation::FloorSegmentation & floors, double min_vertical_change,
  std::vector<double> & offsets)
{
  const int n = static_cast<int>(positions.size());
  std::vector<double> travel(positions.size(), 0.0);
  for (int i = 1; i < n; ++i) {
    const Eigen::Vector3d d = positions[i] - positions[i - 1];
    travel[i] = travel[i - 1] + std::hypot(d.x(), d.y());
  }
  int levelled = 0;
  double offset = 0.0;
  for (std::size_t s = 0; s <= floors.transitions.size(); ++s) {
    const int first = s == 0U ? 0 : floors.transitions[s - 1U].kf_after;
    const int last = s < floors.transitions.size() ? floors.transitions[s].kf_before : n - 1;
    const int next = s < floors.transitions.size() ? floors.transitions[s].kf_after : n;
    std::vector<int> stay;
    for (int i = first; i <= last; ++i) {
      if (floors.floor_ids[i] == floors.floor_ids[first]) {
        stay.push_back(i);
      }
    }
    double rate = 0.0;
    if (climbRate(positions, heights, travel, stay, min_vertical_change, rate)) {
      ++levelled;
    }
    for (int i = first; i < next; ++i) {
      offsets[i] = offset - rate * (travel[std::min(i, last)] - travel[first]);
    }
    if (last >= first) {
      offset = offsets[last];
    }
  }
  return levelled;
}

}  // namespace detail

// odometry: its positions; heights: one independent height per position [m], any datum.
inline HeightCorrection correctMissedFloorChanges(
  const std::vector<Eigen::Vector3d> & odometry, const std::vector<double> & heights,
  const floor_segmentation::FloorSegmentationConfig & config =
  floor_segmentation::FloorSegmentationConfig(),
  bool remove_climb = false)
{
  HeightCorrection result;
  result.offsets.assign(odometry.size(), 0.0);
  if (odometry.empty() || heights.size() != odometry.size()) {
    return result;
  }
  std::vector<Eigen::Vector3d> measured = odometry;
  for (std::size_t i = 0; i < measured.size(); ++i) {
    measured[i].z() = heights[i];
  }
  const floor_segmentation::FloorSegmentation floors =
    floor_segmentation::segmentFloors(measured, config);
  std::vector<double> climb(odometry.size(), 0.0);
  std::vector<Eigen::Vector3d> positions = odometry;
  if (remove_climb) {
    result.levelled_stays =
      detail::climbOffsets(odometry, heights, floors, config.min_vertical_change, climb);
    for (std::size_t i = 0; i < positions.size(); ++i) {
      positions[i].z() += climb[i];
    }
  }
  const int n = static_cast<int>(positions.size());
  const auto poseHeight = [&](int i) {return positions[i].z();};
  const auto measuredHeight = [&](int i) {return heights[i];};

  for (std::size_t t = 0; t < floors.transitions.size(); ++t) {
    const floor_segmentation::FloorTransition & change = floors.transitions[t];
    const int stay_first = t == 0U ? 0 : floors.transitions[t - 1U].kf_after;
    const int stay_last =
      t + 1U < floors.transitions.size() ? floors.transitions[t + 1U].kf_before : n - 1;
    const std::vector<int> departure = detail::window(
      positions, floors.floor_ids, change.kf_before, -1, stay_first, change.kf_before,
      config.plateau_travel_m);
    const std::vector<int> arrival = detail::window(
      positions, floors.floor_ids, change.kf_after, 1, change.kf_after, stay_last,
      config.plateau_travel_m);
    const double measured_before = detail::meanOver(departure, measuredHeight);
    const double measured_change = detail::meanOver(arrival, measuredHeight) - measured_before;
    const double odometry_change =
      detail::meanOver(arrival, poseHeight) - detail::meanOver(departure, poseHeight);
    const double missed = measured_change - odometry_change;
    const double offset_before = result.offsets[change.kf_before];
    double offset = offset_before;
    if (std::abs(missed) >= config.min_vertical_change) {
      offset += missed;
      std::vector<double> revisits;
      for (int i = change.kf_after; i <= stay_last; ++i) {
        if (floors.floor_ids[i] != change.to_level) {
          continue;
        }
        double nearest = config.plateau_travel_m;
        int match = -1;
        for (int k = 0; k <= change.kf_before; ++k) {
          const Eigen::Vector3d d = positions[i] - positions[k];
          const double distance = std::hypot(d.x(), d.y());
          if (floors.floor_ids[k] == change.to_level && distance < nearest) {
            nearest = distance;
            match = k;
          }
        }
        if (match >= 0) {
          revisits.push_back(positions[match].z() + result.offsets[match] - positions[i].z());
        }
      }
      if (!revisits.empty()) {
        const auto middle = revisits.begin() + static_cast<std::ptrdiff_t>(revisits.size() / 2U);
        std::nth_element(revisits.begin(), middle, revisits.end());
        offset = *middle;
      }
      ++result.corrected_transitions;
    }
    // In between (a stop in the cabin's door, a landing): the share of the ride measured so far.
    for (int i = change.kf_before + 1; i < change.kf_after; ++i) {
      const double share = std::abs(measured_change) > 0.0 ?
        std::min(1.0, std::max(0.0, (heights[i] - measured_before) / measured_change)) : 1.0;
      result.offsets[i] = offset_before + share * (offset - offset_before);
    }
    for (int i = change.kf_after; i < n; ++i) {
      result.offsets[i] = offset;
    }
  }
  for (std::size_t i = 0; i < result.offsets.size(); ++i) {
    result.offsets[i] += climb[i];
  }
  return result;
}

// The same correction added to pose-graph nodes (anything with an Eigen isometry `pose`).
// The newest nodes may lack a height (a barometer that stalls); they take the last one, so the
// floors below them keep their correction. Returns the correction that was added.
template<typename Node>
HeightCorrection correctNodes(
  const std::vector<double> & heights, const floor_segmentation::FloorSegmentationConfig & config,
  std::vector<Node> & nodes, bool remove_climb = false)
{
  std::vector<Eigen::Vector3d> positions;
  positions.reserve(nodes.size());
  for (const Node & node : nodes) {
    positions.emplace_back(node.pose.translation());
  }
  std::vector<double> held = heights;
  if (!held.empty() && held.size() < nodes.size()) {
    held.resize(nodes.size(), held.back());
  }
  const HeightCorrection correction = correctMissedFloorChanges(positions, held, config, remove_climb);
  if (correction.corrected_transitions > 0 || correction.levelled_stays > 0) {
    for (std::size_t i = 0; i < nodes.size(); ++i) {
      nodes[i].pose.translation().z() += correction.offsets[i];
    }
  }
  return correction;
}

}  // namespace floor_height_correction
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__FLOOR_HEIGHT_CORRECTION_HPP_
