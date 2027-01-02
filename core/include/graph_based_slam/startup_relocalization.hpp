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
//  * Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in
//    the documentation and/or other materials provided with the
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

#ifndef GRAPH_BASED_SLAM__STARTUP_RELOCALIZATION_HPP_
#define GRAPH_BASED_SLAM__STARTUP_RELOCALIZATION_HPP_

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

#include <small_gicp/points/eigen.hpp>
#include <small_gicp/util/downsampling.hpp>

#include "graph_based_slam/multisession_join.hpp"

namespace graphslam::multisession
{

// Prior-assisted startup registration. The reference keyframes must share one map frame.
// Both the prior and the return value place the query keyframe in that frame.
class StartupRelocalizer
{
public:
  struct Match
  {
    std::size_t reference;
    Eigen::Isometry3d pose;
  };

  // The points of a reference keyframe that are not held in memory (its index -> points in its
  // gravity-aligned frame). Such keyframes are read when they are described or registered and
  // not kept, so a large store costs little memory between searches.
  using PointSource = std::function<std::vector<Eigen::Vector3f>(std::size_t)>;

  explicit StartupRelocalizer(
    std::vector<Keyframe> reference, PointSource source = {}, std::vector<bool> on_demand = {})
  : reference_(std::move(reference)), prepared_(reference_.size()), source_(std::move(source)),
    on_demand_(std::move(on_demand))
  {
    on_demand_.resize(reference_.size(), false);
    if (!source_) {
      std::fill(on_demand_.begin(), on_demand_.end(), false);
    }
    // Ten iterations per stage instead of thirty: on NCLT (five stores, 1416 registrations from
    // Scan Context candidates, 374 verified) the verdicts and poses (within 0.1 m) were the same
    // and registration 2.5 times faster, mostly because candidates from wrong places stop sooner.
    config_.registration_max_iterations = 10;
  }

  const Eigen::Isometry3d & referencePose(std::size_t index) const
  {
    return reference_.at(index).frame;
  }

  std::optional<Match> match(
    const Keyframe & query, const Eigen::Isometry3d & prior)
  {
    if (query.points.empty()) {
      return std::nullopt;
    }
    const auto source = prepare(query);
    if (source.cloud->empty()) {
      return std::nullopt;
    }
    return matchPrepared(source, prior);
  }

  std::optional<Match> matchNearLaunch(const Keyframe & query)
  {
    if (query.points.empty() || reference_.empty()) {
      return std::nullopt;
    }
    constexpr double radius_squared = 25.0;
    const auto origin = reference_.front().frame.translation();
    if (!launch_descriptors_) {
      launch_descriptors_ = descriptors(origin, radius_squared);
    }
    return matchSeeds(
      query, *launch_descriptors_, origin, radius_squared,
      std::numeric_limits<double>::infinity());
  }

  // Describes every stored keyframe now (otherwise the first search does), so that keyframes
  // read on demand are read before a session starts rather than during its first search.
  void describeAll()
  {
    if (!all_descriptors_) {
      all_descriptors_ = descriptors(Eigen::Vector3d::Zero(),
          std::numeric_limits<double>::infinity());
    }
  }

  // Scan Context distances of the closest stored keyframes (index, distance, sector shift).
  std::vector<std::tuple<double, std::size_t, int>> rankAnywhere(
    const Keyframe & query,
    std::size_t count)
  {
    if (!all_descriptors_) {
      all_descriptors_ = descriptors(Eigen::Vector3d::Zero(),
          std::numeric_limits<double>::infinity());
    }
    const auto descriptor = detail::scanContext(query, config_);
    std::vector<std::tuple<double, std::size_t, int>> seeds;
    for (const auto & [i, target] : *all_descriptors_) {
      const auto ranked = ScanContext::distanceWithAlignment(descriptor, target);
      seeds.emplace_back(ranked.distance, i, ranked.shift);
    }
    const auto end = seeds.begin() + std::min(count, seeds.size());
    std::partial_sort(seeds.begin(), end, seeds.end());
    seeds.erase(end, seeds.end());
    return seeds;
  }

  // Search every stored keyframe: the eight closest Scan Context candidates are each verified
  // by registration (with corroboration from a neighbouring keyframe), and the match is refused
  // when two verified candidates disagree. When no candidate is close enough in Scan Context to
  // be registered, the closest `beyond` places a little farther than that are tried with at most `max_points` of the query's
  // points, and one that fits is verified again with all of them.
  std::optional<Match> matchAnywhere(
    const Keyframe & query, std::size_t beyond = 0, std::size_t max_points = 3000)
  {
    if (query.points.empty() || reference_.empty()) {
      return std::nullopt;
    }
    const auto unbounded = std::numeric_limits<double>::infinity();
    if (!all_descriptors_) {
      all_descriptors_ = descriptors(Eigen::Vector3d::Zero(), unbounded);
    }
    // Candidates farther than this in Scan Context distance are not registered: on NCLT they
    // were nearly always places the store does not hold.
    constexpr double max_descriptor_distance = 0.18;
    if (beyond > 0) {
      const auto ranked = rankAnywhere(query, 8);
      if (!ranked.empty() && std::get<0>(ranked.front()) > max_descriptor_distance) {
        // Farther ones are not: between two Oxford colleges, arcades that look alike verified
        // from 0.28 on, over tens of metres.
        return matchBeyond(query, ranked, beyond, max_points);
      }
    }
    return matchSeeds(
      query, *all_descriptors_, Eigen::Vector3d::Zero(), unbounded, max_descriptor_distance);
  }

  // Whether the query fits another place of the store better than this pose of it: the eight stored
  // keyframes closest in Scan Context are registered, and the best fit more than 1 m or 10 degrees
  // away is returned if its share of fitting points is more than `margin` above that of the pose.
  // Places that look alike pass match() one by one; only the comparison tells them apart. It uses
  // at most `max_points` of the query's points: eight places times all of them take long outdoors.
  std::optional<Match> betterElsewhere(
    const Keyframe & query, const Eigen::Isometry3d & pose, double margin = 0.03,
    std::size_t max_points = 3000)
  {
    if (query.points.empty()) {
      return std::nullopt;
    }
    const auto source = thinned(prepare(query), max_points);
    if (source.cloud->empty()) {
      return std::nullopt;
    }
    double best = fit(source, pose) + margin;
    std::optional<Match> result;
    // Of several keyframes at one place only the first is registered, and none at the pose itself.
    std::vector<Eigen::Isometry3d> known{pose};
    const auto is_known = [&known](const Eigen::Isometry3d & place) {
        return std::any_of(known.begin(), known.end(), [&place](const auto & other) {
                   return agrees(other, place, 1.0, 10.0);
          });
      };
    for (const auto & [distance, i, shift] : rankAnywhere(query, 8)) {
      const Eigen::Isometry3d seed = seedPose(i, shift);
      if (is_known(seed)) {
        continue;
      }
      const auto found = matchPrepared(source, seed);
      if (!found || is_known(found->pose)) {
        continue;
      }
      known.push_back(found->pose);
      const double share = fit(source, found->pose);
      if (share > best) {
        best = share;
        result = found;
      }
    }
    return result;
  }

private:
  using Descriptors = std::vector<std::pair<std::size_t, ScanContext::Descriptor>>;

  Descriptors descriptors(const Eigen::Vector3d & origin, double radius_squared) const
  {
    Descriptors result;
    for (std::size_t i = 0; i < reference_.size(); ++i) {
      const auto & frame = reference_[i];
      if (!hasPoints(i) || (frame.frame.translation() - origin).squaredNorm() > radius_squared) {
        continue;
      }
      if (on_demand_[i]) {
        const Keyframe loaded = keyframeAt(i);
        if (!loaded.points.empty()) {
          result.emplace_back(i, detail::scanContext(loaded, config_));
        }
      } else {
        result.emplace_back(i, detail::scanContext(frame, config_));
      }
    }
    return result;
  }

  std::optional<Match> matchSeeds(
    const Keyframe & query, const Descriptors & targets, const Eigen::Vector3d & origin,
    double radius_squared, double max_descriptor_distance)
  {
    const auto descriptor = detail::scanContext(query, config_);
    std::vector<std::tuple<double, std::size_t, int>> seeds;
    for (const auto & [i, target] : targets) {
      const auto ranked = ScanContext::distanceWithAlignment(descriptor, target);
      seeds.emplace_back(ranked.distance, i, ranked.shift);
    }
    const auto end = seeds.begin() + std::min<std::size_t>(8, seeds.size());
    std::partial_sort(seeds.begin(), end, seeds.end());
    if (seeds.empty() || std::get<0>(seeds.front()) > max_descriptor_distance) {
      return std::nullopt;
    }
    const auto source = prepare(query);
    if (source.cloud->empty()) {
      return std::nullopt;
    }
    std::optional<Match> consensus;
    for (auto it = seeds.begin(); it != end; ++it) {
      const auto [distance, i, shift] = *it;
      if (distance > max_descriptor_distance) {
        break;
      }
      const auto found = matchPrepared(source, seedPose(i, shift));
      if (!found || (found->pose.translation() - origin).squaredNorm() > radius_squared) {
        continue;
      }
      if (consensus && !agrees(consensus->pose, found->pose, 0.5, 5.0)) {
        return std::nullopt;
      }
      if (!consensus) {
        consensus = found;
      }
    }
    return consensus;
  }

  // The closest `places` different places of these candidates, registered with few points first.
  std::optional<Match> matchBeyond(
    const Keyframe & query, const std::vector<std::tuple<double, std::size_t, int>> & ranked,
    std::size_t places, std::size_t max_points)
  {
    constexpr double max_distance = 0.26;
    if (ranked.empty() || std::get<0>(ranked.front()) > max_distance) {
      return std::nullopt;
    }
    const auto source = prepare(query);
    if (source.cloud->empty()) {
      return std::nullopt;
    }
    const auto few = thinned(source, max_points);
    std::optional<Match> consensus;
    std::vector<Eigen::Isometry3d> tried;
    for (const auto & [distance, i, shift] : ranked) {
      if (distance > max_distance) {
        break;
      }
      const Eigen::Isometry3d seed = seedPose(i, shift);
      if (std::any_of(tried.begin(), tried.end(), [&seed](const auto & other) {
          return agrees(other, seed, 1.0, 10.0);
        }))
      {
        continue;
      }
      if (tried.size() == places) {
        break;
      }
      tried.push_back(seed);
      auto found = matchPrepared(few, seed);
      if (found && (!consensus || !agrees(consensus->pose, found->pose, 0.5, 5.0))) {
        found = matchPrepared(source, found->pose);
        if (found && consensus) {
          return std::nullopt;
        }
        if (found) {
          consensus = found;
        }
      }
    }
    return consensus;
  }

  // The query's pose when it stands at a stored keyframe, turned by a Scan Context shift.
  Eigen::Isometry3d seedPose(std::size_t i, int shift) const
  {
    Eigen::Isometry3d pose = reference_[i].frame;
    pose.rotate(Eigen::AngleAxisd(shift * 2.0 * M_PI / ScanContext::NUM_SECTORS,
        Eigen::Vector3d::UnitZ()));
    return pose;
  }

  // The share of the query's points that fit one of the stored keyframes near this pose.
  double fit(const detail::Prepared & source, const Eigen::Isometry3d & pose)
  {
    double best = 0.0;
    for (const auto i : neighbors(pose.translation())) {
      best = std::max(best, detail::overlap(target(i), source,
          reference_[i].frame.inverse() * pose, config_.inlier_distance_m));
    }
    return best;
  }

  std::optional<Match> matchPrepared(
    const detail::Prepared & source, const Eigen::Isometry3d & prior)
  {
    std::vector<Candidate> candidates;
    for (const auto i : neighbors(prior.translation())) {
      auto candidate = align(i, source, prior);
      if (candidate.overlap >= config_.min_inlier_fraction) {
        candidates.push_back(std::move(candidate));
      }
    }
    std::sort(candidates.begin(), candidates.end(), [](const auto & a, const auto & b) {
      return a.overlap == b.overlap ? a.reference < b.reference : a.overlap > b.overlap;
    });
    const auto eligible = [&prior](const Candidate & candidate) {
        return agrees(prior, candidate.pose, 2.0, 20.0);
      };
    const auto best = std::find_if(candidates.begin(), candidates.end(), eligible);
    if (best == candidates.end()) {
      return std::nullopt;
    }
    std::size_t support = 0;
    for (const auto & candidate : candidates) {
      if (agrees(best->pose, candidate.pose, 0.5, 5.0)) {
        ++support;
      } else if (candidate.overlap >= best->overlap - 0.05 && eligible(candidate)) {
        return std::nullopt;
      }
    }
    if (support >= 2) {
      return Match{best->reference, best->pose};
    }
    // Recenter the confirmation search on the estimated pose. The initial-pose bound applies
    // to that estimate. Further registrations must corroborate the same pose independently.
    for (const auto i : neighbors(best->pose.translation())) {
      if (i == best->reference) {
        continue;
      }
      const auto candidate = align(i, source, best->pose);
      if (candidate.overlap >= config_.min_inlier_fraction &&
        agrees(best->pose, candidate.pose, 0.5, 5.0))
      {
        return Match{best->reference, best->pose};
      }
    }
    return std::nullopt;
  }

  struct Candidate
  {
    std::size_t reference;
    Eigen::Isometry3d pose;
    double overlap;
  };

  detail::Prepared prepare(const Keyframe & keyframe) const
  {
    const auto thinned = small_gicp::voxelgrid_sampling<
      std::vector<Eigen::Vector3f>, small_gicp::PointCloud>(keyframe.points, 0.2);
    const auto prepared = small_gicp::preprocess_points(*thinned, config_.registration_voxel_m,
        10, 1);
    return {prepared.first, prepared.second};
  }

  // Evenly picked points of a prepared query, with the normals and covariances of the whole one.
  // It has no search tree: it can be registered against a target, but not be one.
  static detail::Prepared thinned(const detail::Prepared & source, std::size_t max_points)
  {
    const std::size_t size = source.cloud->size();
    if (size <= max_points) {
      return source;
    }
    auto cloud = std::make_shared<small_gicp::PointCloud>();
    cloud->resize(max_points);
    for (std::size_t i = 0; i < max_points; ++i) {
      const std::size_t from = i * size / max_points;
      cloud->point(i) = source.cloud->point(from);
      cloud->normal(i) = source.cloud->normal(from);
      cloud->cov(i) = source.cloud->cov(from);
    }
    return {cloud, nullptr};
  }

  static bool agrees(
    const Eigen::Isometry3d & a, const Eigen::Isometry3d & b, double meters, double degrees)
  {
    const auto yaw = [](const Eigen::Isometry3d & pose) {
        return std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
      };
    return (a.translation() - b.translation()).norm() <= meters &&
           std::abs(std::remainder(yaw(a) - yaw(b), 2 * M_PI)) <= degrees * M_PI / 180;
  }

  std::vector<std::size_t> neighbors(const Eigen::Vector3d & position) const
  {
    std::vector<std::pair<double, std::size_t>> nearby;
    for (std::size_t i = 0; i < reference_.size(); ++i) {
      const double distance = (reference_[i].frame.translation() - position).squaredNorm();
      if (distance <= 9.0 && hasPoints(i)) {
        nearby.emplace_back(distance, i);
      }
    }
    const auto count = std::min<std::size_t>(nearby.size(), 3);
    std::partial_sort(nearby.begin(), nearby.begin() + count, nearby.end());
    std::vector<std::size_t> result;
    for (std::size_t i = 0; i < count; ++i) {
      result.push_back(nearby[i].second);
    }
    return result;
  }

  const detail::Prepared & target(std::size_t index)
  {
    if (!prepared_[index]) {
      prepared_[index] =
        on_demand_[index] ? prepare(keyframeAt(index)) : prepare(reference_[index]);
    }
    return *prepared_[index];
  }

  Candidate align(
    std::size_t index, const detail::Prepared & source, const Eigen::Isometry3d & guess)
  {
    const auto & target = this->target(index);
    Eigen::Isometry3d relative = reference_[index].frame.inverse() * guess;
    for (const double distance : config_.registration_distances_m) {
      small_gicp::RegistrationSetting settings;
      settings.type = small_gicp::RegistrationSetting::GICP;
      settings.num_threads = 1;
      settings.max_correspondence_distance = distance;
      settings.max_iterations = config_.registration_max_iterations;
      relative = small_gicp::align(*target.cloud, *source.cloud, *target.tree, relative,
          settings).T_target_source;
    }
    return {index, reference_[index].frame * relative,
      detail::overlap(target, source, relative, config_.inlier_distance_m)};
  }

  bool hasPoints(std::size_t i) const
  {
    return on_demand_[i] || !reference_[i].points.empty();
  }

  Keyframe keyframeAt(std::size_t i) const
  {
    Keyframe loaded;
    loaded.id = reference_[i].id;
    loaded.frame = reference_[i].frame;
    loaded.points = source_(i);
    return loaded;
  }

  JoinConfig config_;
  std::vector<Keyframe> reference_;
  std::vector<std::optional<detail::Prepared>> prepared_;
  std::optional<Descriptors> launch_descriptors_;
  std::optional<Descriptors> all_descriptors_;
  PointSource source_;
  std::vector<bool> on_demand_;
};

}  // namespace graphslam::multisession

#endif  // GRAPH_BASED_SLAM__STARTUP_RELOCALIZATION_HPP_
