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

#ifndef GRAPH_BASED_SLAM__HAND_ADDED_LOOP_HPP_
#define GRAPH_BASED_SLAM__HAND_ADDED_LOOP_HPP_

// Loops a person adds where the search found none (added_loop_edges_path). The person names two
// submaps that see the same place and roughly how they lie to each other; the views are then
// registered around that guess with the free-space check of low_overlap_loop.hpp. The odometry's
// drift says nothing here; instead, of all poses the views do not contradict, the one nearest to
// the guess is taken. How much of the views match does not decide: the next one of equal aisles
// matches better than the right pose from which little is shared. Without a clearly nearest pose,
// or without any that fits, the loop is refused. A radius of 0 takes the pose as given.
//
// The CSV has the header below: the pose is that of submap `to` in the frame of `from`.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <future>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>  // NOLINT(build/include_order)

#include "graph_based_slam/low_overlap_loop.hpp"

namespace graphslam
{
namespace hand_added_loop
{

inline const char * csvHeader() {return "from,to,search_radius_m,tx,ty,tz,qx,qy,qz,qw";}

struct Request
{
  int from {-1};
  int to {-1};
  double search_radius_m {0.0};
  Eigen::Isometry3d relative_pose {Eigen::Isometry3d::Identity()};
};

struct Config
{
  low_overlap_loop::Config registration;
  double search_yaw_deg {15.0};
  // The registration searches x, y and yaw; the height is tried at these steps up to the radius,
  // at most max_height_m, which stays below the next floor.
  double height_step_m {0.5};
  double max_height_m {2.0};
  // Shared floor and ceiling surface elements that the height needs (LevelSurfaces::shared).
  double min_level_score {30.0};
  // Another pose that fits must be this much further from the guess than the nearest one.
  double clearly_nearer_ratio {2.0};
  double clearly_nearer_m {1.0};
};

// Throws std::runtime_error naming the line that is wrong.
inline std::vector<Request> load(const std::string & path, std::size_t submap_count)
{
  std::ifstream input(path);
  std::string line;
  if (!input.is_open()) {
    throw std::runtime_error("added_loop_edges_path: cannot open " + path);
  }
  if (!std::getline(input, line) || line != csvHeader()) {
    throw std::runtime_error(
            "added_loop_edges_path: the header of " + path + " must be " + csvHeader());
  }
  std::vector<Request> requests;
  for (int number = 2; std::getline(input, line); ++number) {
    if (line.empty()) {
      continue;
    }
    const std::string where = "added_loop_edges_path: line " + std::to_string(number) + ": ";
    std::vector<double> v;
    std::stringstream stream(line);
    std::string field;
    while (std::getline(stream, field, ',')) {
      std::size_t used = 0;
      double value = 0.0;
      try {
        value = std::stod(field, &used);
      } catch (const std::exception &) {
        used = 0;
      }
      if (used == 0 || used != field.size() || !std::isfinite(value)) {
        throw std::runtime_error(where + "not a number: '" + field + "'");
      }
      v.push_back(value);
    }
    if (v.size() != 10) {
      throw std::runtime_error(where + "10 fields expected, got " + std::to_string(v.size()));
    }
    const double count = static_cast<double>(submap_count);
    if (v[0] != std::floor(v[0]) || v[1] != std::floor(v[1]) || v[0] < 0.0 || v[1] < 0.0 ||
      v[0] >= count || v[1] >= count || v[0] == v[1])
    {
      throw std::runtime_error(
              where + "from and to must be two different submaps below " +
              std::to_string(submap_count));
    }
    if (v[2] < 0.0 || v[2] > 20.0) {
      throw std::runtime_error(where + "search_radius_m must be between 0 and 20");
    }
    Eigen::Quaterniond q(v[9], v[6], v[7], v[8]);
    if (q.norm() < 1e-6) {
      throw std::runtime_error(where + "the quaternion is zero");
    }
    Request request;
    request.from = static_cast<int>(v[0]);
    request.to = static_cast<int>(v[1]);
    request.search_radius_m = v[2];
    request.relative_pose.linear() = q.normalized().toRotationMatrix();
    request.relative_pose.translation() = Eigen::Vector3d(v[3], v[4], v[5]);
    if (request.from > request.to) {
      std::swap(request.from, request.to);
      request.relative_pose = request.relative_pose.inverse();
    }
    for (const Request & other : requests) {
      if (other.from == request.from && other.to == request.to) {
        throw std::runtime_error(where + "the pair is listed twice");
      }
    }
    requests.push_back(request);
  }
  return requests;
}

struct Result
{
  low_overlap_loop::Result registration;
  Eigen::Isometry3d relative_pose {Eigen::Isometry3d::Identity()};
  double level_score {0.0};  // LevelSurfaces::shared
};

// Floors and ceilings of both views that meet at the pose, less those one view saw through. The
// registration counts upright surfaces only, which match as well a step too high.
class LevelSurfaces
{
public:
  LevelSurfaces(const std::vector<low_overlap_loop::Scan> & views, const Config & config)
  : config_(config.registration), surfels_(collect(views, images_, config_)),
    index_(surfels_, 2.0F * static_cast<float>(config_.surfel_m)) {}
  LevelSurfaces(const LevelSurfaces &) = delete;  // index_ refers to surfels_
  LevelSurfaces & operator=(const LevelSurfaces &) = delete;

  static double shared(
    const LevelSurfaces & from, const LevelSurfaces & to, const Eigen::Isometry3d & to_correction)
  {
    return to.matchedIn(from, to_correction) + from.matchedIn(to, to_correction.inverse());
  }

private:
  using Surfel = low_overlap_loop::detail::Surfel;
  using RangeImage = low_overlap_loop::detail::RangeImage;

  static std::vector<Surfel> collect(
    const std::vector<low_overlap_loop::Scan> & views, std::vector<RangeImage> & images,
    const low_overlap_loop::Config & config)
  {
    std::vector<Surfel> all;
    for (const auto & view : views) {
      low_overlap_loop::detail::addSurfels(view, config.surfel_m, all);
      images.emplace_back(view, config.image_cell_deg);
    }
    all = low_overlap_loop::detail::thin(all, static_cast<float>(config.surfel_m));
    all.erase(
      std::remove_if(
        all.begin(), all.end(), [](const Surfel & s) {
          return low_overlap_loop::detail::upright(s.normal);
        }), all.end());
    return all;
  }

  double matchedIn(const LevelSurfaces & other, const Eigen::Isometry3d & correction) const
  {
    const Eigen::Isometry3f t = correction.cast<float>();
    double score = 0.0;
    for (const Surfel & s : surfels_) {
      const Eigen::Vector3f p = t * s.point;
      const int i = other.index_.find(
        p, t.linear() * s.normal, static_cast<float>(config_.match_normal_cos));
      if (i >= 0 &&
        std::abs(other.index_[i].normal.dot(p - other.index_[i].point)) <=
        config_.match_distance_m)
      {
        score += 1.0;
      } else if (low_overlap_loop::detail::sawThrough(
          other.images_, p, static_cast<float>(config_.free_space_margin_m)))
      {
        score -= 1.0;
      }
    }
    return score;
  }

  low_overlap_loop::Config config_;
  std::vector<RangeImage> images_;
  std::vector<Surfel> surfels_;
  low_overlap_loop::detail::SurfelIndex index_;
};

// How many submaps on each side of `from` and `to` to register: at most `wanted`, and never one
// submap on both sides.
inline int sideWindow(const Request & request, int wanted)
{
  return std::max(0, std::min(wanted, (request.to - request.from - 1) / 2));
}

// The views around the two submaps, each with that submap first and with poses by the odometry.
inline Result registerViews(
  const std::vector<low_overlap_loop::Scan> & from_views,
  const std::vector<low_overlap_loop::Scan> & to_views, const Request & request,
  const Config & config)
{
  Result result;
  if (from_views.empty() || to_views.empty()) {
    return result;
  }
  low_overlap_loop::Config search = config.registration;
  search.window_offset_m = search.window_max_m = request.search_radius_m;
  search.window_per_m = 0.0;
  search.window_yaw_offset_deg = search.window_yaw_max_deg = config.search_yaw_deg;
  search.window_yaw_deg_per_m = 0.0;

  const Eigen::Isometry3d guess = from_views.front().pose * request.relative_pose;
  const Eigen::Isometry3d to_guess = guess * to_views.front().pose.inverse();
  const int steps = static_cast<int>(
    std::floor(std::min(config.max_height_m, request.search_radius_m) / config.height_step_m));
  const LevelSurfaces from_level(from_views, config), to_level(to_views, config);
  struct Fit
  {
    Eigen::Isometry3d pose;  // of submap `to`
    double distance;         // from the guess
    double level;
  };
  struct Height
  {
    low_overlap_loop::Result best;
    std::vector<Fit> fits;
    bool matched_without_height {false};
  };
  const auto tryHeight = [&](int k) {
      Height height;
      const Eigen::Translation3d lift(0.0, 0.0, k * config.height_step_m);
      std::vector<low_overlap_loop::Scan> source = to_views;
      for (auto & scan : source) {
        scan.pose = lift * to_guess * scan.pose;
      }
      std::vector<low_overlap_loop::detail::Hypothesis> poses;
      height.best = low_overlap_loop::closeLoop(source, from_views, 0.0, search, &poses);
      for (const auto & h : poses) {
        const double both = h.score + h.contradicted;
        if (h.matched < search.min_matched || !(both > 0.0) ||
          both < search.min_explained * (both + h.contradicted) ||
          h.information_ratio < search.min_information_ratio)
        {
          continue;
        }
        Fit fit;
        fit.pose = h.correction * source.front().pose;
        fit.distance = (fit.pose.translation() - guess.translation()).norm();
        if (fit.distance > request.search_radius_m) {
          continue;
        }
        fit.level = LevelSurfaces::shared(
          from_level, to_level, fit.pose * to_views.front().pose.inverse());
        if (fit.level < config.min_level_score) {
          height.matched_without_height = true;
          continue;
        }
        height.fits.push_back(fit);
      }
      return height;
    };
  // Each height is its own thread; the results are read in order.
  std::vector<std::future<Height>> heights;
  for (int k = -steps; k <= steps; ++k) {
    heights.push_back(std::async(std::launch::async, tryHeight, k));
  }
  std::vector<Fit> fits;
  bool matched_without_height = false;
  for (auto & pending : heights) {
    const Height height = pending.get();
    if (height.best.score > result.registration.score) {
      result.registration = height.best;  // tells why, if nothing fits
    }
    fits.insert(fits.end(), height.fits.begin(), height.fits.end());
    matched_without_height = matched_without_height || height.matched_without_height;
  }
  const auto nearest_fit = std::min_element(
    fits.begin(), fits.end(), [](const Fit & a, const Fit & b) {
      return a.distance < b.distance;
    });
  if (nearest_fit == fits.end()) {
    if (matched_without_height) {
      result.registration.verdict = low_overlap_loop::Verdict::DEGENERATE;
    } else if (result.registration.verdict == low_overlap_loop::Verdict::ACCEPTED ||
      result.registration.verdict == low_overlap_loop::Verdict::DRIFT)
    {
      result.registration.verdict = low_overlap_loop::Verdict::FEW_MATCHES;
    }
    return result;
  }
  const Fit nearest = *nearest_fit;

  // Once more with every surface element, about the pose found.
  search.window_offset_m = search.window_max_m = 0.3;
  search.window_yaw_offset_deg = search.window_yaw_max_deg = search.step_yaw_deg;
  std::vector<low_overlap_loop::Scan> source = to_views;
  for (auto & scan : source) {
    scan.pose = nearest.pose * to_views.front().pose.inverse() * scan.pose;
  }
  result.registration = low_overlap_loop::closeLoop(source, from_views, 0.0, search);
  result.level_score = nearest.level;
  const Eigen::Isometry3d pose = result.registration.correction * source.front().pose;
  result.relative_pose = from_views.front().pose.inverse() * pose;
  if (result.registration.verdict == low_overlap_loop::Verdict::DRIFT) {
    result.registration.verdict = low_overlap_loop::Verdict::ACCEPTED;
  }
  for (const Fit & other : fits) {
    // Refinements that stopped short of the same place are no other pose (as in closeLoop).
    const bool same = (other.pose.translation() - pose.translation()).norm() < 0.75 &&
      Eigen::AngleAxisd(other.pose.linear().transpose() * pose.linear()).angle() < 0.07;
    if (result.registration.accepted() && !same &&
      (other.distance < config.clearly_nearer_ratio * nearest.distance ||
      other.distance < nearest.distance + config.clearly_nearer_m))
    {
      result.registration.verdict = low_overlap_loop::Verdict::AMBIGUOUS;
    }
  }
  return result;
}

// What the person can do about a refusal.
inline std::string advice(low_overlap_loop::Verdict verdict)
{
  using low_overlap_loop::Verdict;
  switch (verdict) {
    case Verdict::NO_SURFACES: return "one of the submaps has no upright surfaces to align";
    case Verdict::FEW_MATCHES: return "the two views share too little, or the guess is too far off";
    case Verdict::CONTRADICTED:
      return "one view sees through surfaces of the other: not the same place, or a bad guess";
    case Verdict::DEGENERATE:
      return "the shared surfaces leave a direction open (a plain corridor, or no common floor or "
             "ceiling); choose submaps that share more";
    case Verdict::AMBIGUOUS:
      return "another pose fits about as well; give a closer guess and a smaller search_radius_m";
    default: return "";
  }
}

// A request from a program instead of a file, its pair put in order. Throws std::invalid_argument.
inline Request checked(Request request, int submap_count)
{
  const auto known = [&](int index) {return index >= 0 && index < submap_count;};
  if (!known(request.from) || !known(request.to) || request.from == request.to ||
    !(request.search_radius_m >= 0.0 && request.search_radius_m <= 20.0) ||
    !request.relative_pose.matrix().allFinite())
  {
    throw std::invalid_argument(
            "two different submaps below " + std::to_string(submap_count) +
            ", a finite pose and a search radius between 0 and 20 m are needed");
  }
  if (request.from > request.to) {
    std::swap(request.from, request.to);
    request.relative_pose = request.relative_pose.inverse();
  }
  return request;
}

struct Outcome
{
  bool accepted {false};
  Eigen::Isometry3d relative_pose {Eigen::Isometry3d::Identity()};
  double fitness_score {0.0};
  std::string message;  // what was found, or why it was refused
};

// Registers the scans around both submaps of a request, or takes its pose with radius 0.
// view(index): the scan of a submap and its odometry pose; search_submap_num scans on each side.
template<typename ViewT>
Outcome resolve(
  const Request & request, int submap_count, const ViewT & view, int search_submap_num,
  const low_overlap_loop::Config & registration)
{
  Outcome outcome;
  outcome.relative_pose = request.relative_pose;
  if (!(request.search_radius_m > 0.0)) {
    outcome.accepted = true;
    outcome.message = "taken as given";
    return outcome;
  }
  const int side = sideWindow(request, search_submap_num);
  const auto viewsAround = [&](int center) {
      std::vector<low_overlap_loop::Scan> views;
      for (int step = 0; step <= 2 * side; ++step) {
        // center, center - 1, center + 1, ...
        const int i = center + ((step % 2 == 0) ? step / 2 : -(step + 1) / 2);
        if (i >= 0 && i < submap_count) {
          views.push_back(view(i));
        }
      }
      return views;
    };
  Config config;
  config.registration = registration;
  const Result result =
    registerViews(viewsAround(request.from), viewsAround(request.to), request, config);
  const auto & fit = result.registration;
  char text[512];
  if (!fit.accepted()) {
    std::snprintf(
      text, sizeof(text), "refused (%s): %s. matched %.0f, explained %.2f, runner-up %.2f",
      low_overlap_loop::verdictName(fit.verdict), advice(fit.verdict).c_str(), fit.matched,
      fit.explained, fit.runner_up_ratio);
    outcome.message = text;
    return outcome;
  }
  const Eigen::Isometry3d moved = request.relative_pose.inverse() * result.relative_pose;
  std::snprintf(
    text, sizeof(text), "registered %.2f m and %.1f deg from the guess, matched %.0f, "
    "explained %.2f, rmse %.3f m", moved.translation().norm(),
    Eigen::AngleAxisd(moved.rotation()).angle() * 180.0 / M_PI, fit.matched, fit.explained,
    fit.rmse_m);
  outcome.accepted = true;
  outcome.relative_pose = result.relative_pose;
  outcome.fitness_score = fit.rmse_m * fit.rmse_m;
  outcome.message = text;
  return outcome;
}

}  // namespace hand_added_loop
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__HAND_ADDED_LOOP_HPP_
