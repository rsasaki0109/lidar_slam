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

#ifndef GRAPH_BASED_SLAM__JOINT_REGISTRATION_HPP_
#define GRAPH_BASED_SLAM__JOINT_REGISTRATION_HPP_

// Joint registration of all submaps that see the same surfaces.
//
// A pose graph keeps one relative pose per loop, taken where the loop was
// registered; what the clouds would say after the graph has moved is lost, and
// a revisit that no loop was accepted for does not count at all. Here every
// pair of overlapping submaps is a constraint whose value comes from the
// clouds themselves, and it is taken again at the new poses after each solve.
// The idea of minimizing the registration errors over the whole map is GLIM's
// (Koide et al., "Globally Consistent 3D LiDAR Mapping with GPU-accelerated
// GICP Matching Cost Factors", RA-L 2021); this is an independent
// implementation for this repository's pose graph.
//
// Linearized at the current poses, a pair's voxelized GICP cost is a quadratic
// in the relative pose: a pose graph edge at its minimum with its Hessian as
// the information. So the existing pose graph solves the problem (`solve`),
// with its odometry, loop, GNSS and gravity constraints as they are.
//
// A LiDAR whose beams all read a little too high or low sees flat ground as a shallow cone.
// Matched from places next to each other, the cones tilt the poses against each other, and the
// whole map becomes a bowl. The offset is therefore an unknown of the same problem
// (`estimate_elevation`): by the envelope theorem the cost's derivative by the offset is, after a
// solve, the sum over the pairs at their solved poses, and it is linear in the offset, so two
// solves give its zero.
//
// Deterministic: pairs are linearized in parallel, each into its own slot, and
// nothing depends on the thread count.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Core>  // NOLINT(build/include_order)
#include <Eigen/Eigenvalues>  // NOLINT(build/include_order)
#include <Eigen/Geometry>  // NOLINT(build/include_order)
#include <Eigen/LU>  // NOLINT(build/include_order)

#include <pcl/kdtree/kdtree_flann.h>  // NOLINT(build/include_order)
#include <pcl/point_cloud.h>  // NOLINT(build/include_order)
#include <pcl/point_types.h>  // NOLINT(build/include_order)

#include "graph_based_slam/loop_edge_information.hpp"
#include "graph_based_slam/pose_graph_optimization.hpp"

namespace graphslam
{
namespace joint_registration
{

using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Poses = std::vector<Eigen::Isometry3d>;
using Points = std::vector<Eigen::Vector3d>;

struct Config
{
  // Voxel centroid downsampling of each submap before anything else [m].
  double cloud_downsample {0.2};
  // Neighbours a point's normal is estimated from.
  int normal_neighbors {10};
  // Cell sizes of the target maps [m], coarse to fine. The first bounds how much drift can be
  // taken out: a point finds its surface only in the cell it falls into.
  std::vector<double> voxel_sizes {2.0, 1.0, 0.5};
  // The target of a pair is this many submaps on either side of it, at the current poses.
  int target_window {2};
  // Pairs: at least this much travel and at most this much distance apart [m].
  double min_travel {15.0};
  double max_distance {30.0};
  // Least share of the later submap's points that lie on a surface of the earlier one.
  double min_overlap {0.15};
  // Pairs per submap, the best overlapping ones, at least pair_spacing submaps apart.
  int max_pairs_per_submap {4};
  int pair_spacing {5};
  // Of a submap's points about this many are matched against each target, evenly spread; they
  // count for the ones left out.
  int max_points_per_pair {2000};
  // Points of a scan share their errors, so the summed information is far too large.
  double information_scale {0.03};
  // Cauchy kernel on a point's Mahalanobis distance.
  double kernel_width {2.0};
  // Two sides of a wall are different surfaces: normals, turned towards the sensor, must agree.
  double min_normal_cosine {0.5};
  // Solves per voxel size; fewer once no pose moves more than the convergence limits.
  int max_rounds {8};
  double convergence_translation {0.002};
  double convergence_rotation_rad {0.0002};
  // The result is kept only if the matched points of the final pairs fit this much better.
  double min_relative_improvement {0.001};
  // Estimate one elevation offset of the LiDAR's beams along with the poses.
  bool estimate_elevation {true};
  // Expected size of that offset, and the largest one believed [rad].
  double elevation_sigma {0.2 * M_PI / 180.0};
  double max_elevation {1.0 * M_PI / 180.0};
  // The LiDAR in the frame of the clouds; its z axis is the one it spins around.
  Eigen::Isometry3d sensor_pose {Eigen::Isometry3d::Identity()};
  int num_threads {4};
};

// One submap: downsampled points and their normals, turned towards the sensor.
struct Surface
{
  std::vector<Eigen::Vector3f> points;
  std::vector<Eigen::Vector3f> normals;
  // How each point moves per radian of elevation added to its beam.
  std::vector<Eigen::Vector3f> raises;
};

struct Pair
{
  int from {0};
  int to {0};
  double overlap {0.0};
};

struct Linearization
{
  Matrix6d hessian {Matrix6d::Zero()};   // of relative_pose exp([w; v])
  Vector6d gradient {Vector6d::Zero()};  // points towards the minimum
  double score {0.0};                    // sum over matched points of a value in (0, 1]
  std::size_t matched {0};
  // The same quadratic's terms in the elevation offset (minus the offset linearized at).
  Vector6d elevation_cross {Vector6d::Zero()};
  double elevation_hessian {0.0};
  double elevation_gradient {0.0};
};

struct Result
{
  Poses poses;
  bool accepted {false};
  std::string status;  // "refined" | "no_pairs" | "no_improvement" | "empty_input" | "failed"
  std::vector<Pair> pairs;
  int rounds {0};
  double initial_score {0.0};
  double final_score {0.0};
  double max_translation {0.0};
  double max_rotation_rad {0.0};
  // How much too high the beams read [rad], the convention of lidar_elevation_offset_deg.
  double elevation_offset {0.0};
};

// Solves the pose graph with the given constraints added, starting from the given poses.
using Solve = std::function<Poses(
      const std::vector<pose_graph::RegistrationConstraint> &, const Poses &)>;

namespace detail
{

struct CellKey
{
  std::int32_t x;
  std::int32_t y;
  std::int32_t z;
  bool operator==(const CellKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
  bool operator<(const CellKey & other) const
  {
    return x != other.x ? x < other.x : (y != other.y ? y < other.y : z < other.z);
  }
};

struct CellHash
{
  std::size_t operator()(const CellKey & key) const
  {
    std::uint64_t h = static_cast<std::uint32_t>(key.x) * 73856093ULL;
    h ^= static_cast<std::uint32_t>(key.y) * 19349669ULL;
    h ^= static_cast<std::uint32_t>(key.z) * 83492791ULL;
    return static_cast<std::size_t>(h ^ (h >> 17));
  }
};

inline CellKey cellOf(const Eigen::Vector3d & point, double inverse_size)
{
  return CellKey{
    static_cast<std::int32_t>(std::floor(point.x() * inverse_size)),
    static_cast<std::int32_t>(std::floor(point.y() * inverse_size)),
    static_cast<std::int32_t>(std::floor(point.z() * inverse_size))};
}

// Covariance of a point on a surface with this normal: 1 along it, kNormalVariance across it.
constexpr double kNormalVariance = 1e-3;

inline Eigen::Matrix3d planeCovariance(const Eigen::Vector3d & normal)
{
  return Eigen::Matrix3d::Identity() - (1.0 - kNormalVariance) * normal * normal.transpose();
}

struct Cell
{
  Eigen::Vector3d mean {Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal {Eigen::Vector3d::Zero()};
  Eigen::Matrix3d covariance {Eigen::Matrix3d::Zero()};
  Eigen::Vector3d raise {Eigen::Vector3d::Zero()};  // of the mean, per radian of elevation
  int count {0};

  void add(
    const Eigen::Vector3d & point, const Eigen::Vector3d & point_normal,
    const Eigen::Vector3d & point_raise = Eigen::Vector3d::Zero())
  {
    mean += point;
    raise += point_raise;
    normal += point_normal;
    covariance += planeCovariance(point_normal);
    ++count;
  }
  void finish()
  {
    if (count == 0) {return;}
    mean /= count;
    raise /= count;
    covariance /= count;
    const double norm = normal.norm();
    if (norm > 1e-9) {normal /= norm;}
  }
};

// Two surfaces per cell: a map from several places can hold both sides of a wall.
struct Cells
{
  std::unordered_map<CellKey, std::array<Cell, 2>, CellHash> cells;
  double inverse_size {1.0};
  double elevation {0.0};  // the offset the points were added with

  const Cell * find(
    const Eigen::Vector3d & point, const Eigen::Vector3d & normal, double min_cosine) const
  {
    const auto found = cells.find(cellOf(point, inverse_size));
    if (found == cells.end()) {return nullptr;}
    const Cell * best = nullptr;
    double best_cosine = min_cosine;
    for (const Cell & cell : found->second) {
      const double cosine = cell.count > 0 ? cell.normal.dot(normal) : -1.0;
      if (cosine >= best_cosine) {
        best_cosine = cosine;
        best = &cell;
      }
    }
    return best;
  }
};

inline Eigen::Vector3d raiseOf(const Eigen::Vector3d & point, const Eigen::Isometry3d & sensor_pose)
{
  const Eigen::Vector3d axis = sensor_pose.linear().col(2);
  const Eigen::Vector3d ray = point - sensor_pose.translation();
  const double height = ray.dot(axis);
  const Eigen::Vector3d level = ray - height * axis;
  const double radius = level.norm();
  return radius < 1e-6 ? Eigen::Vector3d::Zero() : (radius * axis - height / radius * level).eval();
}

inline Eigen::Vector3d raised(const Surface & surface, std::size_t i, double elevation)
{
  return surface.points[i].cast<double>() + elevation * surface.raises[i].cast<double>();
}

inline Surface makeSurface(const Points & cloud, const Config & config)
{
  // Voxel centroids in the order of their cells, so that the result does not depend on hashing.
  std::vector<std::pair<CellKey, std::size_t>> order;
  order.reserve(cloud.size());
  const double inverse = 1.0 / config.cloud_downsample;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    if (cloud[i].allFinite()) {order.emplace_back(cellOf(cloud[i], inverse), i);}
  }
  std::sort(order.begin(), order.end());
  pcl::PointCloud<pcl::PointXYZ>::Ptr sampled(new pcl::PointCloud<pcl::PointXYZ>);
  for (std::size_t begin = 0; begin < order.size(); ) {
    std::size_t end = begin;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (; end < order.size() && order[end].first == order[begin].first; ++end) {
      sum += cloud[order[end].second];
    }
    const Eigen::Vector3f mean = (sum / static_cast<double>(end - begin)).cast<float>();
    sampled->push_back(pcl::PointXYZ(mean.x(), mean.y(), mean.z()));
    begin = end;
  }

  Surface surface;
  const int wanted = std::max(4, config.normal_neighbors);
  if (static_cast<int>(sampled->size()) < wanted) {return surface;}
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(sampled);
  std::vector<int> neighbors;
  std::vector<float> distances;
  for (const auto & point : sampled->points) {
    if (tree.nearestKSearch(point, wanted, neighbors, distances) < wanted) {continue;}
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const int k : neighbors) {
      mean += (*sampled)[k].getVector3fMap().cast<double>();
    }
    mean /= static_cast<double>(neighbors.size());
    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    for (const int k : neighbors) {
      const Eigen::Vector3d d = (*sampled)[k].getVector3fMap().cast<double>() - mean;
      scatter += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen;
    eigen.computeDirect(scatter);
    // On an edge or in foliage there is no surface, and a line has no normal.
    if (!(eigen.eigenvalues()(0) < 0.1 * eigen.eigenvalues()(1))) {continue;}
    Eigen::Vector3d normal = eigen.eigenvectors().col(0);
    if (!normal.allFinite()) {continue;}
    if (normal.dot(point.getVector3fMap().cast<double>()) > 0.0) {normal = -normal;}
    surface.points.push_back(point.getVector3fMap());
    surface.normals.push_back(normal.cast<float>());
    surface.raises.push_back(
      raiseOf(point.getVector3fMap().cast<double>(), config.sensor_pose).cast<float>());
  }
  return surface;
}

// The surfaces around submap `index`, in its frame.
inline Cells makeCells(
  const std::vector<Surface> & surfaces, const Poses & poses, int index, double size,
  double elevation, const Config & config)
{
  Cells cells;
  cells.elevation = elevation;
  cells.inverse_size = 1.0 / size;
  const int count = static_cast<int>(surfaces.size());
  // The submap itself first: the first normal of a cell decides which side is which.
  std::vector<int> members {index};
  for (int k = 1; k <= config.target_window; ++k) {
    if (index - k >= 0) {members.push_back(index - k);}
    if (index + k < count) {members.push_back(index + k);}
  }
  const Eigen::Isometry3d to_index = poses[static_cast<std::size_t>(index)].inverse();
  for (const int member : members) {
    const Surface & surface = surfaces[static_cast<std::size_t>(member)];
    const Eigen::Isometry3d relative = to_index * poses[static_cast<std::size_t>(member)];
    for (std::size_t i = 0; i < surface.points.size(); ++i) {
      const Eigen::Vector3d point = relative * raised(surface, i, elevation);
      const Eigen::Vector3d normal = relative.linear() * surface.normals[i].cast<double>();
      const Eigen::Vector3d raise = relative.linear() * surface.raises[i].cast<double>();
      std::array<Cell, 2> & sides = cells.cells[cellOf(point, cells.inverse_size)];
      const bool same = sides[0].count == 0 || sides[0].normal.dot(normal) >= 0.0;
      sides[same ? 0 : 1].add(point, normal, raise);
    }
  }
  for (auto & cell : cells.cells) {
    cell.second[0].finish();
    cell.second[1].finish();
  }
  return cells;
}

inline double overlapOf(
  const Cells & target, const Surface & source, const Eigen::Isometry3d & relative,
  double elevation, const Config & config)
{
  constexpr std::size_t kSamples = 400;
  const std::size_t stride = std::max<std::size_t>(1, source.points.size() / kSamples);
  std::size_t checked = 0;
  std::size_t found = 0;
  for (std::size_t i = 0; i < source.points.size(); i += stride) {
    ++checked;
    found += target.find(
      relative * raised(source, i, elevation),
      relative.linear() * source.normals[i].cast<double>(), config.min_normal_cosine) != nullptr;
  }
  return checked == 0 ? 0.0 : static_cast<double>(found) / static_cast<double>(checked);
}

inline Linearization linearize(
  const Cells & target, const Surface & source, const Eigen::Isometry3d & relative,
  double elevation, const Config & config)
{
  Linearization result;
  const Eigen::Matrix3d rotation = relative.linear();
  const double width2 = config.kernel_width * config.kernel_width;
  const std::size_t stride = std::max<std::size_t>(
    1, source.points.size() / static_cast<std::size_t>(std::max(1, config.max_points_per_pair)));
  for (std::size_t i = 0; i < source.points.size(); i += stride) {
    const Eigen::Vector3d local = raised(source, i, elevation);
    const Eigen::Vector3d point = relative * local;
    const Eigen::Vector3d normal = rotation * source.normals[i].cast<double>();
    const Cell * cell = target.find(point, normal, config.min_normal_cosine);
    if (cell == nullptr) {continue;}
    const Eigen::Vector3d error =
      cell->mean + (elevation - target.elevation) * cell->raise - point;
    const Eigen::Matrix3d information =
      (cell->covariance + planeCovariance(normal)).inverse();
    const double distance2 = error.dot(information * error);
    const double weight = 1.0 / (1.0 + distance2 / width2);
    Eigen::Matrix<double, 3, 6> jacobian;
    jacobian.leftCols<3>() = -rotation * loop_information::skew(local);
    jacobian.rightCols<3>() = rotation;
    const Eigen::Matrix<double, 6, 3> weighted = jacobian.transpose() * information * weight;
    result.hessian += weighted * jacobian;
    result.gradient += weighted * error;
    const Eigen::Vector3d raise = rotation * source.raises[i].cast<double>() - cell->raise;
    const Eigen::Vector3d weighted_raise = information * raise * weight;
    result.elevation_cross += weighted * raise;
    result.elevation_hessian += weighted_raise.dot(raise);
    result.elevation_gradient += weighted_raise.dot(error);
    result.score += weight;
    ++result.matched;
  }
  result.hessian *= static_cast<double>(stride);
  result.gradient *= static_cast<double>(stride);
  result.score *= static_cast<double>(stride);
  result.elevation_cross *= static_cast<double>(stride);
  result.elevation_hessian *= static_cast<double>(stride);
  result.elevation_gradient *= static_cast<double>(stride);
  return result;
}

inline Eigen::Isometry3d expRight(const Vector6d & step)
{
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  const double angle = step.head<3>().norm();
  if (angle > 1e-12) {
    result.linear() =
      Eigen::AngleAxisd(angle, step.head<3>() / angle).toRotationMatrix();
  }
  result.translation() = step.tail<3>();
  return result;
}

inline Vector6d logRight(const Eigen::Isometry3d & motion)
{
  const Eigen::AngleAxisd turn(motion.linear());
  Vector6d step;
  step << turn.angle() * turn.axis(), motion.translation();
  return step;
}

// The pose graph edge with the same quadratic: its measurement is the minimum, its information
// the Hessian, in g2o's (translation, quaternion vector = half the rotation) order. Directions
// the surfaces do not hold get no information and no step.
inline pose_graph::RegistrationConstraint toConstraint(
  const Pair & pair, const Linearization & linear, const Eigen::Isometry3d & relative,
  const Config & config, double elevation_step = 0.0)
{
  const Eigen::SelfAdjointEigenSolver<Matrix6d> eigen(linear.hessian);
  const double floor = 1e-6 * std::max(eigen.eigenvalues()(5), 1e-12);
  const Vector6d gradient = linear.gradient - elevation_step * linear.elevation_cross;
  Vector6d step = Vector6d::Zero();
  Matrix6d hessian = Matrix6d::Zero();
  for (int k = 0; k < 6; ++k) {
    const double value = eigen.eigenvalues()(k);
    if (!(value > floor)) {continue;}
    const Vector6d axis = eigen.eigenvectors().col(k);
    step += axis * (axis.dot(gradient) / value);
    hessian += value * axis * axis.transpose();
  }
  pose_graph::RegistrationConstraint constraint;
  constraint.from = pair.from;
  constraint.to = pair.to;
  constraint.relative_pose = relative * expRight(step);
  hessian *= config.information_scale;
  constraint.information.topLeftCorner<3, 3>() = hessian.bottomRightCorner<3, 3>();
  constraint.information.bottomRightCorner<3, 3>() = 4.0 * hessian.topLeftCorner<3, 3>();
  constraint.information.topRightCorner<3, 3>() = 2.0 * hessian.bottomLeftCorner<3, 3>();
  constraint.information.bottomLeftCorner<3, 3>() =
    constraint.information.topRightCorner<3, 3>().transpose();
  return constraint;
}

// Of a submap's pairs the best overlapping ones that are not next to each other.
inline std::vector<Pair> bestSpread(std::vector<Pair> found, const Config & config)
{
  std::stable_sort(
    found.begin(), found.end(),
    [](const Pair & a, const Pair & b) {return a.overlap > b.overlap;});
  std::vector<Pair> best;
  for (const Pair & pair : found) {
    if (static_cast<int>(best.size()) >= config.max_pairs_per_submap) {break;}
    const bool close = std::any_of(
      best.begin(), best.end(), [&](const Pair & kept) {
        return std::abs(kept.from - pair.from) < config.pair_spacing;
      });
    if (!close) {best.push_back(pair);}
  }
  return best;
}

inline std::vector<Pair> selectPairs(
  const std::vector<Surface> & surfaces, const std::vector<Cells> & cells, const Poses & poses,
  const std::vector<double> & travel, double elevation, const Config & config)
{
  const int count = static_cast<int>(poses.size());
  std::vector<std::vector<Pair>> per_submap(poses.size());
#pragma omp parallel for schedule(dynamic, 4) num_threads(config.num_threads)
  for (int to = 0; to < count; ++to) {
    const std::size_t t = static_cast<std::size_t>(to);
    std::vector<Pair> found;
    for (int from = 0; from < to; ++from) {
      const std::size_t f = static_cast<std::size_t>(from);
      if (travel[t] - travel[f] < config.min_travel) {break;}
      if ((poses[t].translation() - poses[f].translation()).norm() > config.max_distance) {
        continue;
      }
      Pair pair;
      pair.from = from;
      pair.to = to;
      pair.overlap = overlapOf(
        cells[f], surfaces[t], poses[f].inverse() * poses[t], elevation, config);
      if (pair.overlap >= config.min_overlap) {found.push_back(pair);}
    }
    per_submap[t] = bestSpread(std::move(found), config);
  }
  std::vector<Pair> pairs;
  for (const auto & found : per_submap) {
    pairs.insert(pairs.end(), found.begin(), found.end());
  }
  return pairs;
}

inline std::vector<Cells> makeAllCells(
  const std::vector<Surface> & surfaces, const Poses & poses, double size, double elevation,
  const Config & config)
{
  std::vector<Cells> cells(poses.size());
#pragma omp parallel for schedule(dynamic, 4) num_threads(config.num_threads)
  for (int i = 0; i < static_cast<int>(poses.size()); ++i) {
    cells[static_cast<std::size_t>(i)] = makeCells(surfaces, poses, i, size, elevation, config);
  }
  return cells;
}

inline std::vector<Linearization> linearizeAll(
  const std::vector<Pair> & pairs, const std::vector<Surface> & surfaces,
  const std::vector<Cells> & cells, const Poses & poses, double elevation, const Config & config)
{
  std::vector<Linearization> results(pairs.size());
#pragma omp parallel for schedule(dynamic, 4) num_threads(config.num_threads)
  for (int k = 0; k < static_cast<int>(pairs.size()); ++k) {
    const Pair & pair = pairs[static_cast<std::size_t>(k)];
    const std::size_t from = static_cast<std::size_t>(pair.from);
    const std::size_t to = static_cast<std::size_t>(pair.to);
    results[static_cast<std::size_t>(k)] =
      linearize(cells[from], surfaces[to], poses[from].inverse() * poses[to], elevation, config);
  }
  return results;
}

inline double scoreOf(
  const std::vector<Pair> & pairs, const std::vector<Surface> & surfaces, const Poses & poses,
  double size, double elevation, const Config & config)
{
  double score = 0.0;
  for (const Linearization & linear : linearizeAll(
      pairs, surfaces, makeAllCells(surfaces, poses, size, elevation, config), poses, elevation,
      config))
  {
    score += linear.score;
  }
  return score;
}

// d(cost)/d(elevation) after a solve with `elevation_step`, the prior on the offset included.
inline double elevationSlope(
  const std::vector<Pair> & pairs, const std::vector<Linearization> & linear, const Poses & before,
  const Poses & after, double elevation, double elevation_step, const Config & config)
{
  double slope = (elevation + elevation_step) / (config.elevation_sigma * config.elevation_sigma);
  for (std::size_t k = 0; k < pairs.size(); ++k) {
    const std::size_t from = static_cast<std::size_t>(pairs[k].from);
    const std::size_t to = static_cast<std::size_t>(pairs[k].to);
    const Vector6d step = logRight(
      (before[from].inverse() * before[to]).inverse() * (after[from].inverse() * after[to]));
    slope += config.information_scale * (
      linear[k].elevation_cross.dot(step) + linear[k].elevation_hessian * elevation_step -
      linear[k].elevation_gradient);
  }
  return slope;
}

}  // namespace detail

inline Result refine(
  const std::vector<Points> & clouds, const Poses & initial, const Config & config,
  const Solve & solve)
{
  Result result;
  result.poses = initial;
  if (clouds.empty() || clouds.size() != initial.size() || config.voxel_sizes.empty()) {
    result.status = "empty_input";
    return result;
  }
  std::vector<Surface> surfaces(clouds.size());
#pragma omp parallel for schedule(dynamic, 4) num_threads(config.num_threads)
  for (int i = 0; i < static_cast<int>(clouds.size()); ++i) {
    surfaces[static_cast<std::size_t>(i)] =
      detail::makeSurface(clouds[static_cast<std::size_t>(i)], config);
  }
  std::vector<double> travel(initial.size(), 0.0);
  for (std::size_t i = 1; i < initial.size(); ++i) {
    travel[i] = travel[i - 1] +
      (initial[i].translation() - initial[i - 1].translation()).norm();
  }

  Poses poses = initial;
  double elevation = 0.0;
  std::vector<Pair> pairs;
  for (const double size : config.voxel_sizes) {
    // A target map is fixed to its submap; that its few neighbours move against it while this
    // size is solved is too little to build all maps again for. The pairs stay as well, or the
    // solves would chase the choice of pairs instead of converging.
    const std::vector<detail::Cells> cells =
      detail::makeAllCells(surfaces, poses, size, elevation, config);
    pairs = detail::selectPairs(surfaces, cells, poses, travel, elevation, config);
    if (pairs.empty()) {break;}
    for (int round = 0; round < config.max_rounds; ++round) {
      const std::vector<Linearization> linear =
        detail::linearizeAll(pairs, surfaces, cells, poses, elevation, config);
      const auto solved = [&](double elevation_step) {
          std::vector<pose_graph::RegistrationConstraint> constraints;
          constraints.reserve(pairs.size());
          for (std::size_t k = 0; k < pairs.size(); ++k) {
            const Eigen::Isometry3d relative =
              poses[static_cast<std::size_t>(pairs[k].from)].inverse() *
              poses[static_cast<std::size_t>(pairs[k].to)];
            constraints.push_back(
              detail::toConstraint(pairs[k], linear[k], relative, config, elevation_step));
          }
          return solve(constraints, poses);
        };
      const auto usable = [&](const Poses & moved) {
          return moved.size() == poses.size() && std::all_of(
            moved.begin(), moved.end(),
            [](const Eigen::Isometry3d & pose) {return pose.matrix().allFinite();});
        };
      Poses moved = solved(0.0);
      double elevation_step = 0.0;
      if (config.estimate_elevation && usable(moved)) {
        constexpr double kProbe = 1e-3;
        const Poses probed = solved(kProbe);
        if (usable(probed)) {
          const double slope =
            detail::elevationSlope(pairs, linear, poses, moved, elevation, 0.0, config);
          const double curvature = (detail::elevationSlope(
              pairs, linear, poses, probed, elevation, kProbe, config) - slope) / kProbe;
          if (curvature > 0.0 && std::isfinite(slope / curvature)) {
            elevation_step = std::max(
              -config.max_elevation,
              std::min(config.max_elevation, elevation - slope / curvature)) - elevation;
            moved = solved(elevation_step);
          }
        }
      }
      ++result.rounds;
      if (!usable(moved)) {
        result.status = "failed";
        return result;
      }
      elevation += elevation_step;
      double translation = 0.0;
      double rotation = 0.0;
      for (std::size_t i = 0; i < poses.size(); ++i) {
        const Eigen::Isometry3d delta = poses[i].inverse() * moved[i];
        translation = std::max(translation, delta.translation().norm());
        rotation = std::max(rotation, Eigen::AngleAxisd(delta.rotation()).angle());
      }
      poses = moved;
      if (translation < config.convergence_translation &&
        rotation < config.convergence_rotation_rad)
      {
        break;
      }
    }
  }
  if (pairs.empty()) {
    result.status = "no_pairs";
    return result;
  }
  result.pairs = pairs;
  const double finest = config.voxel_sizes.back();
  result.initial_score = detail::scoreOf(pairs, surfaces, initial, finest, elevation, config);
  result.final_score = detail::scoreOf(pairs, surfaces, poses, finest, elevation, config);
  if (!(result.final_score >
    result.initial_score * (1.0 + config.min_relative_improvement)))
  {
    result.status = "no_improvement";
    return result;
  }
  for (std::size_t i = 0; i < poses.size(); ++i) {
    const Eigen::Isometry3d delta = initial[i].inverse() * poses[i];
    result.max_translation = std::max(result.max_translation, delta.translation().norm());
    result.max_rotation_rad =
      std::max(result.max_rotation_rad, Eigen::AngleAxisd(delta.rotation()).angle());
  }
  result.elevation_offset = 0.0 - elevation;
  result.poses = poses;
  result.accepted = true;
  result.status = "refined";
  return result;
}

inline std::string reportYaml(const Result & result)
{
  char text[512];
  std::snprintf(
    text, sizeof(text),
    "joint_registration:\n  schema_version: 1\n  status: %s\n  accepted: %s\n"
    "  pairs: %zu\n  rounds: %d\n  initial_score: %.17g\n  final_score: %.17g\n"
    "  max_translation_m: %.17g\n  max_rotation_rad: %.17g\n"
    "  elevation_offset_deg: %.17g\n",
    result.status.c_str(), result.accepted ? "true" : "false", result.pairs.size(),
    result.rounds, result.initial_score, result.final_score, result.max_translation,
    result.max_rotation_rad, result.elevation_offset * 180.0 / M_PI);
  return text;
}

}  // namespace joint_registration
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__JOINT_REGISTRATION_HPP_
