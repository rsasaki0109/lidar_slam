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

#ifndef GRAPH_BASED_SLAM__FLOOR_SEGMENTATION_HPP_
#define GRAPH_BASED_SLAM__FLOOR_SEGMENTATION_HPP_

// Multi-floor segmentation of a keyframe/submap trajectory, after the floor
// manager of StrataSLAM (https://github.com/EasyNavigation/StrataSLAM): every
// keyframe gets a floor level (or "in transition"), floor changes are
// classified as stairs / ramp / elevator, and a loop closure between two
// floors that the segmentation tells apart is refused. Look-alike floors of a
// building are the classic source of false loop closures that fold the map's
// storeys onto each other.
//
// The segmentation is a pure function of the ordered positions and the
// config (O(n), no clock, no randomness), so the backend can recompute it on
// every loop search from the current (optimized) poses and stay deterministic.
//
// Rules (z is the gravity-aligned height of the map frame):
//  * A keyframe stays on the current level while |z - z_ref| < min_vertical_change,
//    where z_ref is the mean height of the keyframes of the current stay that lie
//    within level_tolerance of it.
//  * A climb opens a transition. It becomes a level only once the robot has
//    travelled plateau_travel_m horizontally on a plateau (z within
//    level_tolerance of the plateau's first keyframe) - a stair landing halfway
//    up is not a floor. A transition that comes back within level_tolerance of
//    z_ref is cancelled and its keyframes return to the current level.
//  * A committed plateau joins a known level whose mean height is within
//    level_tolerance (0.4 x min_vertical_change, or 0.4 x floor_height_prior
//    when a prior is given); otherwise it opens a new level. The height compared
//    first is the current level's plus the height change across the transition
//    (plateau against the last plateau_travel_m before the climb), so drift during a
//    stay (a barometer without a base station) does not count; the mean heights
//    decide only when that matches no level.
//  * A transition whose slope (height change over horizontal travel between the
//    last keyframe near the old level and the first plateau keyframe) is below
//    min_transition_slope is odometry z-drift, not a floor change: it is absorbed
//    into the current level, which re-anchors on the plateau.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Core>  // NOLINT(build/include_order)

namespace graphslam
{
namespace floor_segmentation
{

// Label of a keyframe between two levels (stairs, ramp, elevator cabin) or of a
// climb that has not reached a plateau yet.
constexpr int kTransitionFloor = -1;

struct FloorSegmentationConfig
{
  // Height change that leaves the current level [m].
  double min_vertical_change{1.5};
  // Typical storey height [m]; <= 0 disables the prior. With a prior, a plateau
  // joins a level within 0.4 x prior instead of 0.4 x min_vertical_change.
  double floor_height_prior{0.0};
  // Horizontal travel on a plateau that turns a climb into a level [m].
  double plateau_travel_m{10.0};
  // Below this slope (|dz| / horizontal travel) a "climb" is z-drift.
  double min_transition_slope{0.02};
  // Transition classification.
  double elevator_max_horizontal_m{1.5};
  double stairs_min_slope{0.35};
};

enum class TransitionType
{
  STAIRS,
  RAMP,
  ELEVATOR,
  UNKNOWN,
};

inline const char * transitionTypeName(TransitionType type)
{
  switch (type) {
    case TransitionType::STAIRS:
      return "stairs";
    case TransitionType::RAMP:
      return "ramp";
    case TransitionType::ELEVATOR:
      return "elevator";
    case TransitionType::UNKNOWN:
    default:
      return "unknown";
  }
}

struct FloorLevel
{
  int id{0};
  double height_m{0.0};
  int keyframe_count{0};
};

struct FloorTransition
{
  int from_level{0};
  int to_level{0};
  // Last keyframe near the old level and first keyframe of the new level's plateau.
  int kf_before{0};
  int kf_after{0};
  double delta_z_m{0.0};
  double horizontal_travel_m{0.0};
  TransitionType type{TransitionType::UNKNOWN};
};

struct FloorSegmentation
{
  // One entry per keyframe: a FloorLevel::id or kTransitionFloor.
  std::vector<int> floor_ids;
  // In order of first visit; ids are indices into this vector.
  std::vector<FloorLevel> levels;
  std::vector<FloorTransition> transitions;
  // The trajectory ends in a climb that has not reached a plateau.
  bool pending_transition{false};
  int drift_reanchor_count{0};
};

inline double levelTolerance(const FloorSegmentationConfig & config)
{
  const double base = config.floor_height_prior > 0.0 ?
    config.floor_height_prior : config.min_vertical_change;
  return 0.4 * std::max(0.0, base);
}

inline TransitionType classifyTransition(
  double delta_z_m, double horizontal_travel_m, const FloorSegmentationConfig & config)
{
  if (horizontal_travel_m <= config.elevator_max_horizontal_m) {
    return TransitionType::ELEVATOR;
  }
  const double slope = std::abs(delta_z_m) / horizontal_travel_m;
  if (slope >= config.stairs_min_slope) {
    return TransitionType::STAIRS;
  }
  if (slope >= config.min_transition_slope) {
    return TransitionType::RAMP;
  }
  return TransitionType::UNKNOWN;
}

namespace detail
{

inline double horizontalStep(const Eigen::Vector3d & a, const Eigen::Vector3d & b)
{
  return std::hypot(b.x() - a.x(), b.y() - a.y());
}

struct RunningMean
{
  double sum{0.0};
  int count{0};
  void add(double v)
  {
    sum += v;
    ++count;
  }
  double mean() const {return count > 0 ? sum / count : 0.0;}
};

}  // namespace detail

inline FloorSegmentation segmentFloors(
  const std::vector<Eigen::Vector3d> & positions,
  const FloorSegmentationConfig & input_config = FloorSegmentationConfig())
{
  FloorSegmentation result;
  const int n = static_cast<int>(positions.size());
  result.floor_ids.assign(positions.size(), kTransitionFloor);
  if (n == 0) {
    return result;
  }
  FloorSegmentationConfig config = input_config;
  config.min_vertical_change = std::max(1e-3, config.min_vertical_change);
  config.plateau_travel_m = std::max(0.0, config.plateau_travel_m);
  config.min_transition_slope = std::max(0.0, config.min_transition_slope);
  config.elevator_max_horizontal_m = std::max(0.0, config.elevator_max_horizontal_m);
  const double tolerance = levelTolerance(config);

  // Height sums of every level over all its keyframes (FloorLevel::height_m).
  std::vector<detail::RunningMean> level_heights;
  // Height of every level built from the height changes across the transitions.
  std::vector<double> linked_heights;
  const auto open_level = [&]() {
      FloorLevel level;
      level.id = static_cast<int>(result.levels.size());
      result.levels.push_back(level);
      level_heights.emplace_back();
      return level.id;
    };
  const auto label = [&](int index, int level) {
      result.floor_ids[index] = level;
      if (level != kTransitionFloor) {
        level_heights[level].add(positions[index].z());
      }
    };
  const auto unlabel = [&](int index) {
      const int level = result.floor_ids[index];
      if (level != kTransitionFloor) {
        level_heights[level].sum -= positions[index].z();
        --level_heights[level].count;
      }
      result.floor_ids[index] = kTransitionFloor;
    };

  int current = open_level();
  detail::RunningMean stay;  // keyframes of the current stay on `current`
  int stay_start = 0;  // first keyframe of the current stay
  int last_near_ref = 0;  // last keyframe within `tolerance` of the stay's height
  label(0, current);
  stay.add(positions[0].z());
  linked_heights.push_back(0.0);

  bool in_transition = false;
  int transition_start = 0;
  int plateau_start = 0;
  double plateau_anchor_z = 0.0;
  double plateau_travel = 0.0;
  detail::RunningMean plateau;

  for (int i = 1; i < n; ++i) {
    const double z = positions[i].z();
    const double ref = stay.mean();
    if (!in_transition) {
      if (std::abs(z - ref) < config.min_vertical_change) {
        label(i, current);
        if (std::abs(z - ref) <= tolerance) {
          stay.add(z);
          last_near_ref = i;
        }
        continue;
      }
      in_transition = true;
      transition_start = i;
      plateau_start = i;
      plateau_anchor_z = z;
      plateau_travel = 0.0;
      plateau = detail::RunningMean();
      plateau.add(z);
      result.floor_ids[i] = kTransitionFloor;
      continue;
    }

    // In a transition.
    result.floor_ids[i] = kTransitionFloor;
    if (std::abs(z - ref) <= tolerance) {
      // Came back: the excursion was not a floor change.
      for (int k = transition_start; k <= i; ++k) {
        label(k, current);
        if (std::abs(positions[k].z() - ref) <= tolerance) {
          stay.add(positions[k].z());
        }
      }
      last_near_ref = i;
      in_transition = false;
      continue;
    }
    if (std::abs(z - plateau_anchor_z) > tolerance) {
      plateau_start = i;
      plateau_anchor_z = z;
      plateau_travel = 0.0;
      plateau = detail::RunningMean();
      plateau.add(z);
      continue;
    }
    plateau_travel += detail::horizontalStep(positions[i - 1], positions[i]);
    plateau.add(z);
    if (plateau_travel < config.plateau_travel_m) {
      continue;
    }

    // Commit the plateau. Its first keyframes may still be the top of a slow
    // climb (the anchor only follows the height in steps of `tolerance`): trim the
    // leading keyframes that are off the plateau's mean by more than half of it.
    in_transition = false;
    while (plateau_start < i &&
      std::abs(positions[plateau_start].z() - plateau.mean()) > 0.5 * tolerance)
    {
      plateau.sum -= positions[plateau_start].z();
      --plateau.count;
      ++plateau_start;
    }
    const double plateau_height = plateau.mean();
    double horizontal = 0.0;
    for (int k = last_near_ref + 1; k <= plateau_start; ++k) {
      horizontal += detail::horizontalStep(positions[k - 1], positions[k]);
    }
    const double delta_z = plateau_height - ref;
    const bool vertical_enough = horizontal <= config.elevator_max_horizontal_m ||
      std::abs(delta_z) >= config.min_transition_slope * horizontal;
    if (!vertical_enough) {
      // z-drift: stay on the current level, re-anchored on the plateau.
      for (int k = transition_start; k <= i; ++k) {
        label(k, current);
      }
      stay = plateau;
      stay_start = plateau_start;
      last_near_ref = i;
      ++result.drift_reanchor_count;
      continue;
    }

    // Height just before the climb: the end of the stay, over plateau_travel_m.
    detail::RunningMean departure;
    double departure_travel = 0.0;
    for (int k = last_near_ref; k >= stay_start; --k) {
      if (k < last_near_ref) {
        departure_travel += detail::horizontalStep(positions[k], positions[k + 1]);
        if (departure_travel > config.plateau_travel_m) {
          break;
        }
      }
      if (std::abs(positions[k].z() - ref) <= tolerance) {
        departure.add(positions[k].z());
      }
    }
    const double linked_height = linked_heights[current] + plateau_height -
      (departure.count > 0 ? departure.mean() : ref);

    const auto nearest_level = [&](const auto & distance) {
        int nearest = kTransitionFloor;
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t l = 0; l < result.levels.size(); ++l) {
          if (static_cast<int>(l) == current || level_heights[l].count == 0) {
            continue;
          }
          const double d = distance(l);
          if (d <= tolerance && d < best) {
            best = d;
            nearest = static_cast<int>(l);
          }
        }
        return nearest;
      };
    int target = nearest_level(
      [&](std::size_t l) {return std::abs(linked_heights[l] - linked_height);});
    if (target == kTransitionFloor) {
      target = nearest_level(
        [&](std::size_t l) {return std::abs(level_heights[l].mean() - plateau_height);});
    }
    if (target == kTransitionFloor) {
      target = open_level();
      linked_heights.push_back(linked_height);
    }
    // Keyframes between the old level and the plateau are the transition.
    for (int k = last_near_ref + 1; k < plateau_start; ++k) {
      unlabel(k);
    }
    for (int k = plateau_start; k <= i; ++k) {
      label(k, target);
    }
    FloorTransition transition;
    transition.from_level = current;
    transition.to_level = target;
    transition.kf_before = last_near_ref;
    transition.kf_after = plateau_start;
    transition.delta_z_m = delta_z;
    transition.horizontal_travel_m = horizontal;
    transition.type = classifyTransition(delta_z, horizontal, config);
    result.transitions.push_back(transition);

    current = target;
    stay = plateau;
    stay_start = plateau_start;
    last_near_ref = i;
  }
  result.pending_transition = in_transition;

  for (std::size_t l = 0; l < result.levels.size(); ++l) {
    result.levels[l].keyframe_count = level_heights[l].count;
    result.levels[l].height_m = level_heights[l].mean();
  }
  return result;
}

// May the backend try a loop closure between keyframes a and b? Two keyframes on
// levels the segmentation tells apart may not close a loop unless their heights
// are within level_tolerance of each other: odometry height drift on a flat floor
// can look like a ramp and split one floor into two levels (HILTI 2022 exp03), and
// two keyframes at the same height now are not on different storeys. A keyframe in
// a transition may close one only with keyframes less than min_vertical_change
// away in height.
inline bool loopAllowed(
  const FloorSegmentation & segmentation,
  const std::vector<Eigen::Vector3d> & positions,
  int a,
  int b,
  const FloorSegmentationConfig & config = FloorSegmentationConfig())
{
  const int n = static_cast<int>(segmentation.floor_ids.size());
  if (a < 0 || b < 0 || a >= n || b >= n || n != static_cast<int>(positions.size())) {
    return true;
  }
  const int fa = segmentation.floor_ids[a];
  const int fb = segmentation.floor_ids[b];
  const double dz = std::abs(positions[a].z() - positions[b].z());
  if (fa != kTransitionFloor && fb != kTransitionFloor) {
    return fa == fb || dz <= levelTolerance(config);
  }
  return dz < config.min_vertical_change;
}

// Keyframe indices of every level (index = level id); transition keyframes in none.
inline std::vector<std::vector<int>> keyframesPerLevel(const FloorSegmentation & segmentation)
{
  std::vector<std::vector<int>> per_level(segmentation.levels.size());
  for (std::size_t i = 0; i < segmentation.floor_ids.size(); ++i) {
    const int level = segmentation.floor_ids[i];
    if (level >= 0 && level < static_cast<int>(per_level.size())) {
      per_level[level].push_back(static_cast<int>(i));
    }
  }
  return per_level;
}

// A YAML report: levels, transitions and counts (written next to a saved map).
inline std::string formatFloorReportYaml(const FloorSegmentation & segmentation)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(3);
  int transition_keyframes = 0;
  for (const int id : segmentation.floor_ids) {
    if (id == kTransitionFloor) {
      ++transition_keyframes;
    }
  }
  out << "keyframes: " << segmentation.floor_ids.size() << "\n";
  out << "transition_keyframes: " << transition_keyframes << "\n";
  out << "pending_transition: " << (segmentation.pending_transition ? "true" : "false") << "\n";
  out << "drift_reanchor_count: " << segmentation.drift_reanchor_count << "\n";
  out << "levels:\n";
  for (const auto & level : segmentation.levels) {
    out << "  - {id: " << level.id << ", height_m: " << level.height_m
        << ", keyframes: " << level.keyframe_count << "}\n";
  }
  out << "transitions:";
  if (segmentation.transitions.empty()) {
    out << " []";
  }
  out << "\n";
  for (const auto & t : segmentation.transitions) {
    out << "  - {from: " << t.from_level << ", to: " << t.to_level
        << ", type: " << transitionTypeName(t.type) << ", kf_before: " << t.kf_before
        << ", kf_after: " << t.kf_after << ", delta_z_m: " << t.delta_z_m
        << ", horizontal_m: " << t.horizontal_travel_m << "}\n";
  }
  return out.str();
}

}  // namespace floor_segmentation
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__FLOOR_SEGMENTATION_HPP_
