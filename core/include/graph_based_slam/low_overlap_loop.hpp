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

#ifndef GRAPH_BASED_SLAM__LOW_OVERLAP_LOOP_HPP_
#define GRAPH_BASED_SLAM__LOW_OVERLAP_LOOP_HPP_

// Loop registration and verification for two views that share little (two corridors that share
// a junction, the two sides of a row of racks). The usual fitness, the mean distance of all
// source points to the target, grows with every point the target never saw, so a right loop with
// 15 % overlap looks worse than a wrong one. Here a point without a counterpart is judged by the
// free space of the other view's rays:
//   matched       a surface of the other view lies there and faces the same way,
//   contradicted  a ray of the other view passed through the place: it was empty,
//   unseen        hidden, out of range or out of the field of view: says nothing.
// The search covers the window the odometry can have drifted by (x, y, yaw), refines the best
// poses and accepts the best one only if it matches enough, is hardly contradicted, is
// constrained in every horizontal direction and no other pose explains the views about as well.
//
// Eigen only. Deterministic: no threads, no random numbers, ties in input order.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Cholesky>  // NOLINT(build/include_order)
#include <Eigen/Core>  // NOLINT(build/include_order)
#include <Eigen/Eigenvalues>  // NOLINT(build/include_order)
#include <Eigen/Geometry>  // NOLINT(build/include_order)

namespace graphslam
{
namespace low_overlap_loop
{

struct Config
{
  // Search window: what the odometry can have drifted by over the travel between the submaps.
  double window_offset_m {1.0};
  double window_per_m {0.03};
  double window_max_m {8.0};
  double window_yaw_offset_deg {3.0};
  double window_yaw_deg_per_m {0.06};
  double window_yaw_max_deg {20.0};
  double step_m {0.5};
  double step_yaw_deg {2.0};
  int refined_poses {24};

  double surfel_m {0.3};             // voxel of the surface elements
  double match_distance_m {0.2};     // point to plane, and 2 x surfel_m along the surface
  double match_normal_cos {0.8};
  double free_space_margin_m {0.4};  // a ray must have gone on for this much further
  double image_cell_deg {2.0};

  // Acceptance.
  int min_matched {60};                // matched surface elements that are not floor or ceiling
  double min_explained {0.95};          // matched / (matched + contradicted)
  double min_information_ratio {0.1};   // weakest / strongest horizontal direction
  double max_runner_up_ratio {0.85};    // score of the best other pose / score of the best pose
  // The shift must be one the odometry can have drifted by: along the path, plus what the heading
  // error the loop shows can have displaced it by. The next one of equal aisles matches perfectly,
  // but needs a large shift without a turn.
  double drift_offset_m {0.5};
  double drift_per_m {0.02};
  double drift_rotation_lever {0.3};
};

struct Scan
{
  std::vector<Eigen::Vector3f> points;  // in the sensor frame
  Eigen::Isometry3d pose {Eigen::Isometry3d::Identity()};  // sensor in the world (odometry)
};

enum class Verdict
{
  ACCEPTED, NO_SURFACES, FEW_MATCHES, CONTRADICTED, DEGENERATE, AMBIGUOUS, DRIFT
};

inline const char * verdictName(Verdict verdict)
{
  switch (verdict) {
    case Verdict::ACCEPTED: return "accepted";
    case Verdict::NO_SURFACES: return "no_surfaces";
    case Verdict::FEW_MATCHES: return "few_matches";
    case Verdict::CONTRADICTED: return "contradicted";
    case Verdict::DEGENERATE: return "degenerate";
    case Verdict::DRIFT: return "drift";
    default: return "ambiguous";
  }
}

struct Result
{
  Verdict verdict {Verdict::NO_SURFACES};
  // Moves the source from its stored pose onto the target, in the world frame.
  Eigen::Isometry3d correction {Eigen::Isometry3d::Identity()};
  double matched {0.0};
  double contradicted {0.0};
  double explained {0.0};
  double score {0.0};
  double runner_up_ratio {0.0};
  double information_ratio {0.0};
  double rmse_m {0.0};
  bool accepted() const {return verdict == Verdict::ACCEPTED;}
};

namespace detail
{

struct Surfel
{
  Eigen::Vector3f point;
  Eigen::Vector3f normal;  // towards the sensor
};

inline std::int64_t cellKey(int x, int y, int z)
{
  return ((static_cast<std::int64_t>(x) & 0x1fffff) << 42) |
         ((static_cast<std::int64_t>(y) & 0x1fffff) << 21) |
         (static_cast<std::int64_t>(z) & 0x1fffff);
}

inline Eigen::Vector3i cellOf(const Eigen::Vector3f & p, float size)
{
  return Eigen::Vector3i(
    static_cast<int>(std::floor(p.x() / size)), static_cast<int>(std::floor(p.y() / size)),
    static_cast<int>(std::floor(p.z() / size)));
}

inline bool upright(const Eigen::Vector3f & normal) {return std::abs(normal.z()) < 0.5F;}

// Surface elements of one scan, in the world frame.
inline void addSurfels(const Scan & scan, double size, std::vector<Surfel> & out)
{
  struct Cell
  {
    double n {0.0};
    Eigen::Vector3d sum {Eigen::Vector3d::Zero()};
    Eigen::Matrix3d outer {Eigen::Matrix3d::Zero()};
    Eigen::Vector3i index {Eigen::Vector3i::Zero()};
  };
  std::unordered_map<std::int64_t, std::size_t> lookup;
  std::vector<Cell> cells;
  for (const auto & p : scan.points) {
    if (!p.allFinite()) {
      continue;
    }
    const Eigen::Vector3i c = cellOf(p, static_cast<float>(size));
    const auto entry = lookup.emplace(cellKey(c.x(), c.y(), c.z()), cells.size());
    if (entry.second) {
      cells.emplace_back();
      cells.back().index = c;
    }
    Cell & cell = cells[entry.first->second];
    const Eigen::Vector3d d = p.cast<double>();
    cell.n += 1.0;
    cell.sum += d;
    cell.outer += d * d.transpose();
  }
  const Eigen::Isometry3f pose = scan.pose.cast<float>();
  for (const Cell & cell : cells) {
    double n = 0.0;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d outer = Eigen::Matrix3d::Zero();
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          const auto it = lookup.find(
            cellKey(cell.index.x() + dx, cell.index.y() + dy, cell.index.z() + dz));
          if (it != lookup.end()) {
            n += cells[it->second].n;
            sum += cells[it->second].sum;
            outer += cells[it->second].outer;
          }
        }
      }
    }
    if (n < 6.0) {
      continue;
    }
    const Eigen::Vector3d mean = sum / n;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(
      outer / n - mean * mean.transpose());
    const Eigen::Vector3d values = eigen.eigenvalues();
    // Flat, and wider than a line of points.
    if (values(0) > 0.1 * values(1) || values(1) < 0.05 * values(2)) {
      continue;
    }
    Surfel surfel;
    // On the fitted plane, at this cell's points.
    const Eigen::Vector3d at = cell.sum / cell.n;
    Eigen::Vector3d normal = eigen.eigenvectors().col(0);
    const Eigen::Vector3d point = at - normal * normal.dot(at - mean);
    if (normal.dot(point) > 0.0) {
      normal = -normal;
    }
    surfel.point = pose * point.cast<float>();
    surfel.normal = pose.linear() * normal.cast<float>();
    out.push_back(surfel);
  }
}

// One surface element per voxel and facing.
inline std::vector<Surfel> thin(const std::vector<Surfel> & in, float size)
{
  std::unordered_map<std::int64_t, std::vector<Eigen::Vector3f>> taken;
  std::vector<Surfel> out;
  for (const auto & s : in) {
    const Eigen::Vector3i c = cellOf(s.point, size);
    auto & normals = taken[cellKey(c.x(), c.y(), c.z())];
    bool seen = false;
    for (const auto & n : normals) {
      seen = seen || n.dot(s.normal) > 0.8F;
    }
    if (!seen) {
      normals.push_back(s.normal);
      out.push_back(s);
    }
  }
  return out;
}

class SurfelIndex
{
public:
  SurfelIndex(const std::vector<Surfel> & surfels, float cell)
  : surfels_(surfels), cell_(cell)
  {
    for (std::size_t i = 0; i < surfels.size(); ++i) {
      const Eigen::Vector3i c = cellOf(surfels[i].point, cell_);
      cells_[cellKey(c.x(), c.y(), c.z())].push_back(static_cast<int>(i));
    }
  }

  // The nearest surface element within the cell size that faces the same way; -1: none.
  int find(const Eigen::Vector3f & p, const Eigen::Vector3f & normal, float min_cos) const
  {
    const Eigen::Vector3i c = cellOf(p, cell_);
    int best = -1;
    float best_distance = cell_ * cell_;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          const auto it = cells_.find(cellKey(c.x() + dx, c.y() + dy, c.z() + dz));
          if (it == cells_.end()) {
            continue;
          }
          for (const int i : it->second) {
            const float distance = (surfels_[i].point - p).squaredNorm();
            if (distance < best_distance && surfels_[i].normal.dot(normal) > min_cos) {
              best_distance = distance;
              best = i;
            }
          }
        }
      }
    }
    return best;
  }

  const Surfel & operator[](int i) const {return surfels_[static_cast<std::size_t>(i)];}

private:
  const std::vector<Surfel> & surfels_;
  float cell_;
  std::unordered_map<std::int64_t, std::vector<int>> cells_;
};

// What one scan saw: the nearest return in each direction. A direction without a return (sky,
// glass, out of range) is unknown, not free.
class RangeImage
{
public:
  RangeImage(const Scan & scan, double cell_deg)
  : to_sensor_(scan.pose.inverse().cast<float>()),
    columns_(static_cast<int>(std::lround(360.0 / cell_deg))),
    rows_(static_cast<int>(std::lround(180.0 / cell_deg)))
  {
    const float inf = std::numeric_limits<float>::infinity();
    std::vector<float> nearest(static_cast<std::size_t>(columns_ * rows_), inf);
    for (const auto & p : scan.points) {
      const float range = p.norm();
      if (std::isfinite(range) && range > 0.1F) {
        float & r = nearest[cell(p, range)];
        r = std::min(r, range);
      }
    }
    // The nearest return of the 3 x 3 cells around, so that an edge is not looked past; unknown
    // if the cell itself had none.
    range_ = nearest;
    for (int row = 0; row < rows_; ++row) {
      for (int column = 0; column < columns_; ++column) {
        float & r = range_[static_cast<std::size_t>(row * columns_ + column)];
        for (int i = std::max(0, row - 1); i <= std::min(rows_ - 1, row + 1); ++i) {
          for (int j = column - 1; j <= column + 1 && std::isfinite(r); ++j) {
            r = std::min(
              r, nearest[static_cast<std::size_t>(i * columns_ + (j + columns_) % columns_)]);
          }
        }
        if (!std::isfinite(r)) {
          r = 0.0F;
        }
      }
    }
  }

  // Did the scan look through this place?
  bool sawThrough(const Eigen::Vector3f & world, float margin) const
  {
    const Eigen::Vector3f p = to_sensor_ * world;
    const float range = p.norm();
    return range > 0.5F && range_[cell(p, range)] > range * 1.03F + margin;
  }

private:
  std::size_t cell(const Eigen::Vector3f & p, float range) const
  {
    const float pi = static_cast<float>(M_PI);
    const float azimuth = (std::atan2(p.y(), p.x()) + pi) / (2.0F * pi);
    const float elevation =
      std::asin(std::max(-1.0F, std::min(1.0F, p.z() / range))) / pi + 0.5F;
    const int column = std::min(columns_ - 1, static_cast<int>(azimuth * columns_));
    const int row = std::min(rows_ - 1, static_cast<int>(elevation * rows_));
    return static_cast<std::size_t>(row * columns_ + column);
  }

  Eigen::Isometry3f to_sensor_;
  int columns_;
  int rows_;
  std::vector<float> range_;
};

inline bool sawThrough(
  const std::vector<RangeImage> & images, const Eigen::Vector3f & world, float margin)
{
  for (const auto & image : images) {
    if (image.sawThrough(world, margin)) {
      return true;
    }
  }
  return false;
}

// Upright surfaces as a grid of bit masks of the headings they face, widened by one cell and one
// heading, for the coarse search.
class FacingGrid
{
public:
  static constexpr int kSectors = 16;

  FacingGrid(const std::vector<Surfel> & surfels, float cell)
  : cell_(cell)
  {
    for (const auto & s : surfels) {
      if (!upright(s.normal)) {
        continue;
      }
      const int k = sector(std::atan2(s.normal.y(), s.normal.x()));
      const std::uint32_t mask = bit(k - 1) | bit(k) | bit(k + 1);
      const Eigen::Vector3i c = cellOf(s.point, cell_);
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dz = -1; dz <= 1; ++dz) {
            cells_[cellKey(c.x() + dx, c.y() + dy, c.z() + dz)] |= mask;
          }
        }
      }
    }
  }

  bool matches(const Eigen::Vector3f & p, int heading_sector) const
  {
    const Eigen::Vector3i c = cellOf(p, cell_);
    const auto it = cells_.find(cellKey(c.x(), c.y(), c.z()));
    return it != cells_.end() && (it->second & bit(heading_sector)) != 0U;
  }

  static int sector(float heading)
  {
    return static_cast<int>(std::floor(heading / (2.0F * static_cast<float>(M_PI)) * kSectors));
  }

private:
  static std::uint32_t bit(int k) {return 1U << ((k % kSectors + kSectors) % kSectors);}

  float cell_;
  std::unordered_map<std::int64_t, std::uint32_t> cells_;
};

struct Hypothesis
{
  double coarse {0.0};
  double dx {0.0};
  double dy {0.0};
  double yaw {0.0};
  Eigen::Isometry3d correction {Eigen::Isometry3d::Identity()};
  double matched {0.0};
  double contradicted {0.0};
  double score {0.0};
  double rmse {0.0};
  double information_ratio {0.0};
};

inline Eigen::Isometry3d exp6(const Eigen::Matrix<double, 6, 1> & x)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  const double angle = x.head<3>().norm();
  if (angle > 1e-12) {
    t.linear() = Eigen::AngleAxisd(angle, x.head<3>() / angle).toRotationMatrix();
  }
  t.translation() = x.tail<3>();
  return t;
}

// Point to plane, only between surfaces that face the same way, about the query position. The
// odometry knows gravity, so roll and pitch are held to it.
inline void refine(
  const std::vector<Surfel> & source, const SurfelIndex & target, const Eigen::Vector3d & center,
  const Config & config, Hypothesis & h)
{
  const double sigma = 0.05;
  for (int iteration = 0; iteration < 20; ++iteration) {
    const double limit = iteration < 8 ? 0.5 : config.match_distance_m;
    Eigen::Matrix<double, 6, 6> a = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
    const Eigen::Isometry3f t = h.correction.cast<float>();
    for (const auto & s : source) {
      const Eigen::Vector3f p = t * s.point;
      const Eigen::Vector3f n = t.linear() * s.normal;
      const int i = target.find(p, n, static_cast<float>(config.match_normal_cos));
      if (i < 0) {
        continue;
      }
      const Eigen::Vector3d normal = target[i].normal.cast<double>();
      const double r = normal.dot((p - target[i].point).cast<double>());
      if (std::abs(r) > limit) {
        continue;
      }
      const double w = 1.0 / (sigma * sigma) / (1.0 + r * r / (0.1 * 0.1));
      Eigen::Matrix<double, 6, 1> j;
      j.head<3>() = (p.cast<double>() - center).cross(normal);
      j.tail<3>() = normal;
      a += w * j * j.transpose();
      b -= w * r * j;
    }
    // Priors: roll and pitch 1 deg around the odometry's; the rest only keeps an unconstrained
    // direction in place.
    const Eigen::Matrix3d rotation = h.correction.linear();
    const Eigen::Vector3d tilt = rotation.col(2).cross(Eigen::Vector3d::UnitZ());
    const double level = 1.0 / std::pow(M_PI / 180.0, 2);
    a(0, 0) += level;
    a(1, 1) += level;
    b(0) += level * tilt.x();
    b(1) += level * tilt.y();
    a.diagonal().array() += 10.0;
    const Eigen::Matrix<double, 6, 1> x = a.ldlt().solve(b);
    if (!x.allFinite()) {
      return;
    }
    const Eigen::Isometry3d about =
      Eigen::Translation3d(center) * exp6(x) * Eigen::Translation3d(-center);
    h.correction = about * h.correction;
    if (iteration > 9 && x.norm() < 1e-4) {
      break;
    }
  }
}

// Matched and contradicted upright surface elements of both views at the pose.
inline void judge(
  const std::vector<Surfel> & source, const std::vector<Surfel> & target,
  const SurfelIndex & source_index, const SurfelIndex & target_index,
  const std::vector<RangeImage> & source_images, const std::vector<RangeImage> & target_images,
  const Config & config, Hypothesis & h)
{
  const float margin = static_cast<float>(config.free_space_margin_m);
  double matched[2] = {0.0, 0.0};
  double contradicted[2] = {0.0, 0.0};
  double squared = 0.0;
  Eigen::Matrix2d information = Eigen::Matrix2d::Zero();
  for (int side = 0; side < 2; ++side) {
    const auto & from = side == 0 ? source : target;
    const auto & index = side == 0 ? target_index : source_index;
    const auto & images = side == 0 ? target_images : source_images;
    const Eigen::Isometry3f t =
      (side == 0 ? h.correction : Eigen::Isometry3d(h.correction.inverse())).cast<float>();
    for (const auto & s : from) {
      if (!upright(s.normal)) {
        continue;
      }
      const Eigen::Vector3f p = t * s.point;
      const Eigen::Vector3f n = t.linear() * s.normal;
      const int i = index.find(p, n, static_cast<float>(config.match_normal_cos));
      const double r = i < 0 ? 1e9 : index[i].normal.dot(p - index[i].point);
      if (std::abs(r) <= config.match_distance_m) {
        matched[side] += 1.0;
        if (side == 0) {
          squared += r * r;
          const Eigen::Vector2d horizontal = n.head<2>().cast<double>();
          information += horizontal * horizontal.transpose();
        }
      } else if (sawThrough(images, p, margin)) {
        contradicted[side] += 1.0;
      }
    }
  }
  h.matched = std::min(matched[0], matched[1]);
  h.contradicted = contradicted[0] + contradicted[1];
  const double both = matched[0] + matched[1];
  h.score = both - h.contradicted;
  h.rmse = matched[0] > 0.0 ? std::sqrt(squared / matched[0]) : 0.0;
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigen(information);
  h.information_ratio = eigen.eigenvalues()(1) > 0.0 ?
    eigen.eigenvalues()(0) / eigen.eigenvalues()(1) : 0.0;
}

}  // namespace detail

// source: the query submap first, then its predecessors; target: the submaps around the
// candidate. travel_m: the odometry's travel between them. tried: takes every refined pose, best
// score first.
inline Result closeLoop(
  const std::vector<Scan> & source_scans, const std::vector<Scan> & target_scans,
  double travel_m, const Config & config, std::vector<detail::Hypothesis> * tried = nullptr)
{
  Result result;
  if (source_scans.empty() || target_scans.empty()) {
    return result;
  }
  const float size = static_cast<float>(config.surfel_m);
  std::vector<detail::Surfel> raw_source, raw_target;
  std::vector<detail::RangeImage> source_images, target_images;
  for (const auto & scan : source_scans) {
    detail::addSurfels(scan, config.surfel_m, raw_source);
    source_images.emplace_back(scan, config.image_cell_deg);
  }
  for (const auto & scan : target_scans) {
    detail::addSurfels(scan, config.surfel_m, raw_target);
    target_images.emplace_back(scan, config.image_cell_deg);
  }
  const std::vector<detail::Surfel> source = detail::thin(raw_source, size);
  const std::vector<detail::Surfel> target = detail::thin(raw_target, size);
  const detail::SurfelIndex source_index(source, 2.0F * size);
  const detail::SurfelIndex target_index(target, 2.0F * size);

  std::vector<detail::Surfel> upright;
  for (const auto & s : source) {
    if (detail::upright(s.normal)) {
      upright.push_back(s);
    }
  }
  if (upright.empty()) {
    return result;
  }

  // Coarse search about the query position.
  const Eigen::Vector3d center = source_scans.front().pose.translation();
  const double window =
    std::min(config.window_max_m, config.window_offset_m + config.window_per_m * travel_m);
  const double window_yaw = std::min(
    config.window_yaw_max_deg,
    config.window_yaw_offset_deg + config.window_yaw_deg_per_m * travel_m);
  const detail::FacingGrid grid(target, static_cast<float>(config.step_m));
  const std::size_t stride = std::max<std::size_t>(1, upright.size() / 1000);
  const int steps = static_cast<int>(std::ceil(window / config.step_m));
  const int yaw_steps = static_cast<int>(std::ceil(window_yaw / config.step_yaw_deg));
  std::vector<detail::Hypothesis> coarse;
  std::vector<std::pair<Eigen::Vector3f, int>> turned;
  for (int k = -yaw_steps; k <= yaw_steps; ++k) {
    const double yaw = k * config.step_yaw_deg * M_PI / 180.0;
    const Eigen::Matrix3f rotation =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix().cast<float>();
    turned.clear();
    for (std::size_t i = 0; i < upright.size(); i += stride) {
      const Eigen::Vector3f n = rotation * upright[i].normal;
      turned.emplace_back(
        rotation * (upright[i].point - center.cast<float>()) + center.cast<float>(),
        detail::FacingGrid::sector(std::atan2(n.y(), n.x())));
    }
    for (int ix = -steps; ix <= steps; ++ix) {
      for (int iy = -steps; iy <= steps; ++iy) {
        detail::Hypothesis h;
        h.dx = ix * config.step_m;
        h.dy = iy * config.step_m;
        h.yaw = yaw;
        if (h.dx * h.dx + h.dy * h.dy > window * window + 1e-9) {
          continue;
        }
        const Eigen::Vector3f shift(static_cast<float>(h.dx), static_cast<float>(h.dy), 0.0F);
        int count = 0;
        for (const auto & entry : turned) {
          count += grid.matches(entry.first + shift, entry.second) ? 1 : 0;
        }
        h.coarse = count;
        coarse.push_back(h);
      }
    }
  }
  std::stable_sort(
    coarse.begin(), coarse.end(),
    [](const detail::Hypothesis & a, const detail::Hypothesis & b) {return a.coarse > b.coarse;});

  std::vector<detail::Hypothesis> poses;
  for (const auto & h : coarse) {
    if (static_cast<int>(poses.size()) >= config.refined_poses || h.coarse <= 0.0) {
      break;
    }
    bool near = false;
    for (const auto & kept : poses) {
      near = near || (std::hypot(kept.dx - h.dx, kept.dy - h.dy) < 2.1 * config.step_m &&
        std::abs(kept.yaw - h.yaw) < 2.1 * config.step_yaw_deg * M_PI / 180.0);
    }
    if (!near) {
      poses.push_back(h);
    }
  }
  if (poses.empty()) {
    return result;
  }
  std::vector<detail::Surfel> sample;
  const std::size_t sample_stride = std::max<std::size_t>(1, source.size() / 1500);
  for (std::size_t i = 0; i < source.size(); i += sample_stride) {
    sample.push_back(source[i]);
  }
  for (auto & h : poses) {
    h.correction = Eigen::Translation3d(center + Eigen::Vector3d(h.dx, h.dy, 0.0)) *
      Eigen::AngleAxisd(h.yaw, Eigen::Vector3d::UnitZ()) * Eigen::Translation3d(-center);
    detail::refine(sample, target_index, center, config, h);
    detail::judge(
      source, target, source_index, target_index, source_images, target_images, config, h);
  }
  std::stable_sort(
    poses.begin(), poses.end(),
    [](const detail::Hypothesis & a, const detail::Hypothesis & b) {return a.score > b.score;});
  if (tried != nullptr) {
    *tried = poses;
  }
  detail::Hypothesis best = poses.front();
  detail::refine(source, target_index, center, config, best);
  detail::judge(
    source, target, source_index, target_index, source_images, target_images, config, best);

  double runner_up = 0.0;
  for (std::size_t i = 1; i < poses.size(); ++i) {
    const Eigen::Isometry3d d = best.correction.inverse() * poses[i].correction;
    const double moved = (poses[i].correction * center - best.correction * center).norm();
    if (moved > 0.75 || Eigen::AngleAxisd(d.linear()).angle() > 4.0 * M_PI / 180.0) {
      runner_up = std::max(runner_up, poses[i].score);
      break;
    }
  }
  result.correction = best.correction;
  result.matched = best.matched;
  result.contradicted = best.contradicted;
  const double both = best.score + best.contradicted;
  result.explained = both > 0.0 ? both / (both + best.contradicted) : 0.0;
  result.score = best.score;
  result.runner_up_ratio = best.score > 0.0 ? runner_up / best.score : 1.0;
  result.information_ratio = best.information_ratio;
  result.rmse_m = best.rmse;
  const double turned_by = Eigen::AngleAxisd(best.correction.linear()).angle();
  const double drift_cap = config.drift_offset_m +
    travel_m * (config.drift_per_m + config.drift_rotation_lever * turned_by);
  if (best.matched < config.min_matched) {
    result.verdict = Verdict::FEW_MATCHES;
  } else if (result.explained < config.min_explained) {
    result.verdict = Verdict::CONTRADICTED;
  } else if (result.information_ratio < config.min_information_ratio) {
    result.verdict = Verdict::DEGENERATE;
  } else if ((best.correction * center - center).norm() > drift_cap) {
    result.verdict = Verdict::DRIFT;
  } else if (result.runner_up_ratio > config.max_runner_up_ratio) {
    result.verdict = Verdict::AMBIGUOUS;
  } else {
    result.verdict = Verdict::ACCEPTED;
  }
  return result;
}

}  // namespace low_overlap_loop
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__LOW_OVERLAP_LOOP_HPP_
