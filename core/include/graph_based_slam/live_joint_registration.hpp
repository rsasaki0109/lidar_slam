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

#ifndef GRAPH_BASED_SLAM__LIVE_JOINT_REGISTRATION_HPP_
#define GRAPH_BASED_SLAM__LIVE_JOINT_REGISTRATION_HPP_

// Joint registration while driving (live_joint_registration).
//
// joint_registration.hpp registers all overlapping submaps after the drive. Here the same pairs
// are kept from submap to submap, so each one costs little: a new submap is paired with the
// earlier ones that see the same surfaces, only these pairs are linearized, and the pose graph is
// solved again. Of the older pairs, those whose submaps have moved against each other since are
// linearized again as well. After a loop that moves the map a long way, everything is paired
// afresh from the poses that the loops alone give.
//
// Not deterministic only in when it runs: the same submaps and loops in the same steps give the
// same poses for any number of threads.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <utility>
#include <vector>

#include "graph_based_slam/joint_registration.hpp"

namespace graphslam
{
namespace joint_registration
{

struct LiveConfig
{
  Config registration;
  // Solves per voxel size for new pairs.
  int rounds_per_size {2};
  // A pair is linearized again once its submaps moved this much against each other.
  double relinearize_translation {0.03};
  double relinearize_rotation_rad {0.2 * M_PI / 180.0};
  // From this much on, coarse to fine like a new pair.
  double coarse_translation {0.25};
  // At most this many older pairs per update; the ones that moved most go first.
  int max_relinearized {100};
};

class LiveJointRegistration
{
public:
  explicit LiveJointRegistration(LiveConfig config = LiveConfig())
  : config_(std::move(config)) {}

  // The cloud of the next submap, in its frame.
  void add(const Points & cloud)
  {
    surfaces_.push_back(detail::makeSurface(cloud, config_.registration));
  }

  std::size_t size() const {return surfaces_.size();}
  std::size_t pairs() const {return pairs_.size();}
  std::size_t solves() const {return solves_;}
  // How much too high the beams read [rad], as Result::elevation_offset.
  double elevationOffset() const {return 0.0 - elevation_;}
  const Poses & poses() const {return poses_;}

  // The poses of all submaps added so far as far as they are known: the last update's, carried on
  // by the odometry.
  Poses predicted(const Poses & odometry) const
  {
    Poses poses = poses_;
    for (std::size_t i = poses.size(); i < odometry.size(); ++i) {
      poses.push_back(
        i == 0 ? odometry[0] : poses[i - 1] * (odometry[i - 1].inverse() * odometry[i]));
    }
    return poses;
  }

  // Pairs and registers the submaps added since the last update, from `start` (predicted(), or
  // with `afresh` the poses that the loops alone give; then all pairs are chosen again).
  // loops_changed: `solve` has other loops than the last time.
  const Poses & update(
    const Poses & start, bool loops_changed, bool afresh, const Solve & solve)
  {
    if (start.size() != surfaces_.size() || start.empty()) {return poses_;}
    std::size_t first = poses_.size();
    if (afresh) {
      first = 0;
      pairs_.clear();
      coarse_cells_.clear();
    }
    poses_ = start;
    travel_.assign(start.size(), 0.0);
    for (std::size_t i = 1; i < start.size(); ++i) {
      travel_[i] = travel_[i - 1] + (start[i].translation() - start[i - 1].translation()).norm();
    }
    const std::size_t known = pairs_.size();
    select(first);
    std::vector<std::size_t> active;
    for (std::size_t k = known; k < pairs_.size(); ++k) {active.push_back(k);}
    if (active.empty() && loops_changed && !afresh) {
      step(active, config_.registration.voxel_sizes.back(), solve);
    }
    refine(active, solve);
    if (config_.registration.estimate_elevation && !active.empty()) {estimateElevation(solve);}
    // What the new pairs moved.
    for (int round = 0; round < config_.rounds_per_size; ++round) {
      std::vector<std::size_t> far;
      const std::vector<std::size_t> stale = moved(&far);
      if (stale.empty()) {break;}
      if (!far.empty()) {
        refine(far, solve);
      } else if (!step(stale, config_.registration.voxel_sizes.back(), solve)) {
        break;
      }
    }
    return poses_;
  }

private:
  struct LivePair
  {
    Pair pair;
    Eigen::Isometry3d linearized_at {Eigen::Isometry3d::Identity()};
    Linearization linear;
    double elevation {0.0};  // linearized with this offset
  };

  Eigen::Isometry3d relative(const Pair & pair) const
  {
    return poses_[static_cast<std::size_t>(pair.from)].inverse() *
           poses_[static_cast<std::size_t>(pair.to)];
  }

  // The best overlapping earlier submaps of each submap from `first` on.
  void select(std::size_t first)
  {
    const Config & config = config_.registration;
    std::vector<int> needed;
    for (std::size_t from = 0; from < poses_.size(); ++from) {
      if (coarse_cells_.count(static_cast<int>(from)) != 0) {continue;}
      for (std::size_t to = std::max(first, from + 1); to < poses_.size(); ++to) {
        if (candidate(from, to)) {
          needed.push_back(static_cast<int>(from));
          break;
        }
      }
    }
    build(needed, config.voxel_sizes.front(), coarse_cells_);
    const int count = static_cast<int>(poses_.size());
    std::vector<std::vector<Pair>> found(poses_.size());
#pragma omp parallel for schedule(dynamic, 1) num_threads(config.num_threads)
    for (int to = static_cast<int>(first); to < count; ++to) {
      const std::size_t t = static_cast<std::size_t>(to);
      std::vector<Pair> candidates;
      for (int from = 0; from < to; ++from) {
        if (!candidate(static_cast<std::size_t>(from), t)) {continue;}
        Pair pair;
        pair.from = from;
        pair.to = to;
        pair.overlap = detail::overlapOf(
          coarse_cells_.at(from), surfaces_[t], relative(pair), elevation_, config);
        if (pair.overlap >= config.min_overlap) {candidates.push_back(pair);}
      }
      found[t] = detail::bestSpread(std::move(candidates), config);
    }
    for (const auto & of_submap : found) {
      for (const Pair & pair : of_submap) {
        LivePair live;
        live.pair = pair;
        pairs_.push_back(live);
      }
    }
  }

  // The robot went away and came back: min_travel more than the way straight there. Between
  // places passed one after the other the registration only repeats the odometry, with the errors
  // of the LiDAR added: on a drive out it made the drift in height half as large again.
  bool candidate(std::size_t from, std::size_t to) const
  {
    const double distance = (poses_[to].translation() - poses_[from].translation()).norm();
    return distance <= config_.registration.max_distance &&
           travel_[to] - travel_[from] - distance >= config_.registration.min_travel;
  }

  void build(const std::vector<int> & indices, double size, std::map<int, detail::Cells> & cells)
  {
    std::vector<detail::Cells> built(indices.size());
#pragma omp parallel for schedule(dynamic, 1) num_threads(config_.registration.num_threads)
    for (int k = 0; k < static_cast<int>(indices.size()); ++k) {
      const std::size_t i = static_cast<std::size_t>(k);
      built[i] = detail::makeCells(
        surfaces_, poses_, indices[i], size, elevation_, config_.registration);
    }
    for (std::size_t i = 0; i < indices.size(); ++i) {
      cells[indices[i]] = std::move(built[i]);
    }
  }

  // Linearizes the active pairs at the present poses with cells of `size` and solves the graph.
  // False when there is nothing more to gain.
  bool step(const std::vector<std::size_t> & active, double size, const Solve & solve)
  {
    std::map<int, detail::Cells> cells;
    return step(active, size, solve, cells);
  }

  bool step(
    const std::vector<std::size_t> & active, double size, const Solve & solve,
    std::map<int, detail::Cells> & cells)
  {
    const Config & config = config_.registration;
    std::vector<int> needed;
    for (const std::size_t k : active) {
      if (cells.count(pairs_[k].pair.from) == 0) {needed.push_back(pairs_[k].pair.from);}
    }
    std::sort(needed.begin(), needed.end());
    needed.erase(std::unique(needed.begin(), needed.end()), needed.end());
    build(needed, size, cells);
#pragma omp parallel for schedule(dynamic, 1) num_threads(config.num_threads)
    for (int n = 0; n < static_cast<int>(active.size()); ++n) {
      LivePair & live = pairs_[active[static_cast<std::size_t>(n)]];
      live.linearized_at = relative(live.pair);
      live.elevation = elevation_;
      live.linear = detail::linearize(
        cells.at(live.pair.from), surfaces_[static_cast<std::size_t>(live.pair.to)],
        live.linearized_at, elevation_, config);
    }
    const Poses solved = solveWith(elevation_, solve);
    if (solved.empty()) {return false;}
    double translation = 0.0;
    double rotation = 0.0;
    for (std::size_t i = 0; i < solved.size(); ++i) {
      const Eigen::Isometry3d delta = poses_[i].inverse() * solved[i];
      translation = std::max(translation, delta.translation().norm());
      rotation = std::max(rotation, Eigen::AngleAxisd(delta.rotation()).angle());
    }
    poses_ = solved;
    largest_move_ = translation;
    return translation >= config.convergence_translation ||
           rotation >= config.convergence_rotation_rad;
  }

  // The poses with this elevation offset; empty when the solver failed.
  Poses solveWith(double elevation, const Solve & solve)
  {
    std::vector<pose_graph::RegistrationConstraint> constraints;
    constraints.reserve(pairs_.size());
    for (const LivePair & live : pairs_) {
      constraints.push_back(detail::toConstraint(
          live.pair, live.linear, live.linearized_at, config_.registration,
          elevation - live.elevation));
    }
    Poses solved = solve(constraints, poses_);
    ++solves_;
    if (solved.size() != poses_.size() || !std::all_of(
        solved.begin(), solved.end(),
        [](const Eigen::Isometry3d & pose) {return pose.matrix().allFinite();}))
    {
      solved.clear();
    }
    return solved;
  }

  // d(cost)/d(elevation) at the solved poses of this offset, as detail::elevationSlope.
  double slope(const Poses & poses, double elevation) const
  {
    const Config & config = config_.registration;
    double sum = elevation / (config.elevation_sigma * config.elevation_sigma);
    for (const LivePair & live : pairs_) {
      const Vector6d step = detail::logRight(
        live.linearized_at.inverse() * (
          poses[static_cast<std::size_t>(live.pair.from)].inverse() *
          poses[static_cast<std::size_t>(live.pair.to)]));
      sum += config.information_scale * (
        live.linear.elevation_cross.dot(step) +
        live.linear.elevation_hessian * (elevation - live.elevation) -
        live.linear.elevation_gradient);
    }
    return sum;
  }

  // The offset at which the slope is zero, and its poses. poses_ are solved with elevation_.
  void estimateElevation(const Solve & solve)
  {
    constexpr double kProbe = 1e-3;
    const Poses probed = solveWith(elevation_ + kProbe, solve);
    if (probed.empty()) {return;}
    const double here = slope(poses_, elevation_);
    const double curvature = (slope(probed, elevation_ + kProbe) - here) / kProbe;
    if (!(curvature > 0.0) || !std::isfinite(here / curvature)) {return;}
    const double limit = config_.registration.max_elevation;
    const double elevation =
      std::max(-limit, std::min(limit, elevation_ - here / curvature));
    const Poses solved = solveWith(elevation, solve);
    if (solved.empty()) {return;}
    elevation_ = elevation;
    poses_ = solved;
  }

  void refine(const std::vector<std::size_t> & active, const Solve & solve)
  {
    if (active.empty()) {return;}
    const std::vector<double> & sizes = config_.registration.voxel_sizes;
    for (std::size_t s = 0; s < sizes.size(); ++s) {
      std::map<int, detail::Cells> cells;
      for (int round = 0; round < config_.rounds_per_size; ++round) {
        if (!step(active, sizes[s], solve, cells)) {break;}
        // Nearly there: the finest cells hold the surfaces already.
        if (largest_move_ < 0.1 * sizes.back()) {break;}
      }
      if (largest_move_ < 0.1 * sizes.back() && s + 2 < sizes.size()) {s = sizes.size() - 2;}
    }
  }

  // The pairs to linearize again, and among them those that need it coarse to fine.
  std::vector<std::size_t> moved(std::vector<std::size_t> * far) const
  {
    std::vector<std::pair<double, std::size_t>> stale;
    for (std::size_t k = 0; k < pairs_.size(); ++k) {
      const Eigen::Isometry3d delta = pairs_[k].linearized_at.inverse() * relative(pairs_[k].pair);
      const double translation = delta.translation().norm();
      const double excess = std::max(
        translation / config_.relinearize_translation,
        Eigen::AngleAxisd(delta.rotation()).angle() / config_.relinearize_rotation_rad);
      if (excess <= 1.0) {continue;}
      stale.emplace_back(-excess, k);
    }
    std::sort(stale.begin(), stale.end());
    if (stale.size() > static_cast<std::size_t>(config_.max_relinearized)) {
      stale.resize(static_cast<std::size_t>(config_.max_relinearized));
    }
    std::vector<std::size_t> result;
    for (const auto & entry : stale) {
      const LivePair & live = pairs_[entry.second];
      if ((live.linearized_at.inverse() * relative(live.pair)).translation().norm() >
        config_.coarse_translation)
      {
        far->push_back(entry.second);
      }
      result.push_back(entry.second);
    }
    return result;
  }

  LiveConfig config_;
  std::vector<Surface> surfaces_;
  Poses poses_;
  std::vector<double> travel_;
  std::vector<LivePair> pairs_;
  std::map<int, detail::Cells> coarse_cells_;
  double elevation_ {0.0};
  double largest_move_ {0.0};  // of a submap in the last step
  std::size_t solves_ {0};
};

}  // namespace joint_registration
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__LIVE_JOINT_REGISTRATION_HPP_
