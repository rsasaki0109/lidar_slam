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

#ifndef GRAPH_BASED_SLAM__POSE_GRAPH_OPTIMIZATION_HPP_
#define GRAPH_BASED_SLAM__POSE_GRAPH_OPTIMIZATION_HPP_

// The g2o pose-graph assembly + optimization extracted from
// doPoseAdjustment() as a pure function of plain data (v0.6 Phase 1;
// this becomes the Phase 2 BackendCore optimize step). The construction
// order mirrors the historical code exactly — vertex i, then its adjacent
// edges, then IMU edges, loop edges, GNSS anchors — so optimization
// results match the pre-extraction behaviour bit for bit.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>  // NOLINT(build/include_order)
#include <Eigen/Geometry>  // NOLINT(build/include_order)
#include <Eigen/StdVector>  // NOLINT(build/include_order)

#include "g2o/core/block_solver.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/core/optimization_algorithm_with_hessian.h"
#include "g2o/core/robust_kernel_impl.h"
#include "g2o/core/solver.h"
#include "g2o/core/sparse_block_matrix.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/core/sparse_optimizer_terminate_action.h"
#include "g2o/solvers/eigen/linear_solver_eigen.h"
#include "g2o/types/slam3d/edge_se3.h"
#include "g2o/types/slam3d/vertex_se3.h"
#ifndef GRAPH_BASED_SLAM_WITH_G2O
#define GRAPH_BASED_SLAM_WITH_G2O 1
#endif
#include "graph_based_slam/adjacent_edge_covariance_weighting.hpp"
#include "graph_based_slam/gravity_prior_edge.hpp"
#include "graph_based_slam/loop_edge_information.hpp"
#include "graph_based_slam/loop_edge_robustifier.hpp"
#include "graph_based_slam/plane_revisit_edge.hpp"

namespace graphslam
{
namespace pose_graph
{

struct SubmapNode
{
  Eigen::Isometry3d pose {Eigen::Isometry3d::Identity()};
  std::array<double, 36> odometry_covariance {};
  // The first submap of another session (multi-session graphs): no adjacent edge reaches back
  // across it, since the sessions share no odometry.
  bool session_start {false};
  // The first submap after an odometry failure (odometry_health_gate.hpp): adjacent edges
  // reaching back across it get AdjacentEdgeConfig::break_info_scale of their information.
  bool odometry_break_before {false};
  // Submap steps of odometry between the previous node and this one: more than 1 where submaps
  // in between left the graph. Adjacent edges are weaker by the steps they span.
  int odometry_steps {1};
  // Where the optimization starts from, instead of the odometry pose (an earlier solution).
  bool has_estimate {false};
  Eigen::Isometry3d estimate {Eigen::Isometry3d::Identity()};
  // > 0: absolute roll/pitch prior (GravityPriorEdge) holding this node's
  // body-frame up direction at gravity_up_body, information per axis of that
  // unit-vector error (~rad^-2); yaw stays free. 0 = no prior.
  double gravity_prior_info {0.0};
  Eigen::Vector3d gravity_up_body {Eigen::Vector3d::UnitZ()};
};

struct LoopConstraint
{
  int from {0};
  int to {0};
  Eigen::Isometry3d relative_pose {Eigen::Isometry3d::Identity()};
  double fitness_score {0.0};
  // Information of relative_pose exp([w; v]) from the loop registration
  // (loop_edge_information.hpp), when it reports one.
  bool registration_information_valid {false};
  Eigen::Matrix<double, 6, 6> registration_information {Eigen::Matrix<double, 6, 6>::Zero()};
  // Added by a person: weighted by LoopEdgeConfig::trusted_info_*, without the robust kernel, and
  // never pruned.
  bool trusted {false};
};

// Pre-built relative measurement between submap `from` and `to` whose
// rotation comes from IMU integration (the caller owns the IMU buffer).
struct ImuRotationConstraint
{
  int from {0};
  int to {0};
  Eigen::Isometry3d measurement {Eigen::Isometry3d::Identity()};
};

// Pre-matched GNSS anchor for one submap (the caller owns the GNSS buffer
// and the nearest-measurement matching).
struct GnssConstraint
{
  int submap_index {0};
  Eigen::Vector3d position {Eigen::Vector3d::Zero()};
  Eigen::Vector3d info_diag {Eigen::Vector3d::Zero()};
  // Antenna phase centre in the submap (base) frame; zero = the base origin.
  Eigen::Vector3d antenna_offset {Eigen::Vector3d::Zero()};
  // > 0: Huber kernel on the anchor residual (in sigmas).
  double robust_kernel_delta {0.0};
};

struct PlaneRevisitConstraint
{
  int from {0};
  int to {0};
  PlaneRevisitMeasurement measurement;
  double normal_info_weight {10.0};
  double offset_info_weight {10.0};
  double robust_kernel_delta {1.0};
};

// A pair of overlapping submaps linearized at its current poses (joint_registration.hpp):
// the minimum of its registration cost and the cost's Hessian, in g2o EdgeSE3 order.
struct RegistrationConstraint
{
  int from {0};
  int to {0};
  Eigen::Isometry3d relative_pose {Eigen::Isometry3d::Identity()};
  Eigen::Matrix<double, 6, 6> information {Eigen::Matrix<double, 6, 6>::Zero()};
};

struct AdjacentEdgeConfig
{
  int num_adjacent_pose_constraints {5};
  bool split_trans_rot {false};
  double info_weight {1000.0};
  double info_weight_trans {1000.0};
  double info_weight_rot {1000.0};
  degeneracy::AdjacentEdgeCovarianceWeightingConfig covariance_weighting {};
  // Information scale of an adjacent edge spanning an odometry break
  // (SubmapNode::odometry_break_before): weak, so loop closures and GNSS can
  // correct the jump, but nonzero, so the graph stays connected.
  double break_info_scale {1e-5};
};

struct LoopEdgeConfig
{
  double info_weight {100.0};
  std::string robust_kernel_type {"NONE"};
  double robust_kernel_delta {1.0};
  // When both are positive, every loop edge gets this fixed information
  // (translation, rotation) instead of info_weight / fitness: the
  // registration fitness barely predicts the edge's accuracy
  // (bench_report chapter 19). 0 keeps the fitness-based information.
  double constant_info_trans {0.0};
  double constant_info_rot {0.0};
  // Information of LoopConstraint::trusted edges: 2 cm and 0.2 deg (g2o's rotation error is half
  // the angle), so that one of them closes the drift of a long drive.
  double trusted_info_trans {2.5e3};
  double trusted_info_rot {3.3e5};
  // Post-optimization pruning of loop edges the rest of the graph disagrees
  // with (optimizePoseGraph). After optimizing, the loop whose measurement
  // is furthest from the optimized relative pose is dropped and the graph
  // optimized again, but only if it is beyond prune_max_translation [m] or
  // prune_max_rotation_deg and, optimized without it, it still is, the other
  // loops end up nearer their limits than it was, and at least one of them
  // fits within both (support: one loop alone is never pruned, nor the loops
  // a graph too stiff to close all of). Up to prune_max_rounds loops per call.
  bool prune_inconsistent {false};
  double prune_max_translation {0.5};
  double prune_max_rotation_deg {5.0};
  int prune_max_rounds {3};
};

// Information matrix of one loop edge (g2o EdgeSE3 order: translation first).
inline Eigen::Matrix<double, 6, 6> loopEdgeInformation(
  const LoopEdgeConfig & loop_cfg, double fitness_score)
{
  if (loop_cfg.constant_info_trans > 0.0 && loop_cfg.constant_info_rot > 0.0) {
    Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
    information.topLeftCorner<3, 3>().diagonal().setConstant(loop_cfg.constant_info_trans);
    information.bottomRightCorner<3, 3>().diagonal().setConstant(loop_cfg.constant_info_rot);
    return information;
  }
  const double fitness = std::max(fitness_score, 1e-3);
  return Eigen::Matrix<double, 6, 6>::Identity() * (loop_cfg.info_weight / fitness);
}

inline Eigen::Matrix<double, 6, 6> loopEdgeInformation(
  const LoopEdgeConfig & loop_cfg, const LoopConstraint & loop_constraint)
{
  if (loop_constraint.trusted) {
    LoopEdgeConfig trusted = loop_cfg;
    trusted.constant_info_trans = loop_cfg.trusted_info_trans;
    trusted.constant_info_rot = loop_cfg.trusted_info_rot;
    return loopEdgeInformation(trusted, loop_constraint.fitness_score);
  }
  return loopEdgeInformation(loop_cfg, loop_constraint.fitness_score);
}

// How the Levenberg-Marquardt steps start and end. The default is g2o's: a first damping scaled to
// the largest information in the graph, and steps until nothing changes any more.
struct SolverConfig
{
  // > 0: the first damping. g2o's keeps the long bends of a kilometres-long graph from moving for
  // the first 10-20 steps; a small one lets them move at once (a step that makes the error worse
  // is still taken back and damped more).
  double initial_damping {0.0};
  // > 0: stop once a step improves the error by less than this fraction.
  double min_relative_improvement {0.0};
  // OptimizationResult::pose_graph_g2o; writing it takes as long as a few steps.
  bool write_g2o {true};
};

// For the optimization after each loop, which starts from the solution of the one before
// (LoopSearchPoses::startFrom). Neither value works alone: with g2o's damping, a start near the
// solution makes such small steps that the second one stops them up to a metre short.
inline SolverConfig resumedSolverConfig()
{
  SolverConfig config;
  config.initial_damping = 1e-4;
  config.min_relative_improvement = 1e-9;
  return config;
}

struct ImuEdgeConfig
{
  double info_roll_pitch {100.0};
  double info_yaw {10.0};
};

struct OptimizationResult
{
  std::vector<Eigen::Isometry3d> poses;
  // Canonical g2o artifact bytes. Persistence belongs to an outer output
  // port; the optimizer never opens a path or touches the filesystem.
  std::string pose_graph_g2o;
  // Post-optimization adjacent-edge chi2 contributions, for the caller's
  // NIS auto-scale update (finite values only, in edge construction order).
  std::vector<double> adjacent_chi2;
  std::vector<double> adjacent_trans_chi2;
  std::vector<double> adjacent_rot_chi2;
  int plane_revisit_edges {0};
  double plane_revisit_chi2_before {0.0};
  double plane_revisit_chi2_after {0.0};
  // compute_marginals: whether marginal_covariances holds a result, and the
  // marginal covariance of each submap pose (in g2o's VertexSE3 minimal
  // coordinates: translation, quaternion vector part) at the optimized
  // estimate, from every edge in the graph with its robust kernel weight;
  // zero for a fixed vertex (pose_graph_uncertainty.hpp summarizes them).
  bool marginals_valid {false};
  std::vector<Eigen::Matrix<double, 6, 6>,
    Eigen::aligned_allocator<Eigen::Matrix<double, 6, 6>>> marginal_covariances;
  // With the marginals: Cov(x_i, x_newest) for every submap i (newest = the last), zero for a
  // fixed vertex; what predicting the effect of a loop edge to the newest needs
  // (pose_graph_uncertainty::predictedCovarianceAfterLoop).
  std::vector<Eigen::Matrix<double, 6, 6>,
    Eigen::aligned_allocator<Eigen::Matrix<double, 6, 6>>> newest_cross_covariances;
  // LoopEdgeConfig::prune_inconsistent: indices into the loop constraints
  // that were left out of these poses, in increasing order.
  std::vector<int> pruned_loops;
  // The same loops as (from, to) submap pairs.
  std::vector<std::pair<int, int>> pruned_loop_pairs;
  // optimizePoseGraphSofteningOdometry: what the adjacent edges' information was multiplied by.
  double odometry_info_scale {1.0};
};

// How far a loop measurement is from the relative pose of two optimized
// poses: translation [m] and rotation angle [rad] of meas^-1 * (T_from^-1 T_to).
struct LoopResidual
{
  double translation {0.0};
  double rotation {0.0};
};

inline LoopResidual loopResidual(
  const std::vector<Eigen::Isometry3d> & poses, const LoopConstraint & loop)
{
  LoopResidual residual;
  const int count = static_cast<int>(poses.size());
  if (loop.from < 0 || loop.to < 0 || loop.from >= count || loop.to >= count) {
    return residual;
  }
  const Eigen::Isometry3d error = loop.relative_pose.inverse() *
    (poses[static_cast<std::size_t>(loop.from)].inverse() *
    poses[static_cast<std::size_t>(loop.to)]);
  residual.translation = error.translation().norm();
  residual.rotation = Eigen::AngleAxisd(error.rotation()).angle();
  return residual;
}

// max(translation / max_translation, rotation / max_rotation): above 1 = outside the limits.
inline double loopResidualExcess(const LoopResidual & residual, const LoopEdgeConfig & loop_cfg)
{
  const double max_rotation = loop_cfg.prune_max_rotation_deg * std::acos(-1.0) / 180.0;
  return std::max(
    residual.translation / loop_cfg.prune_max_translation, residual.rotation / max_rotation);
}

// What to collect for the caller's NIS auto-scale update; NONE skips the
// post-optimization error recomputation entirely (matching the historical
// cost when auto-scale is off).
enum class Chi2Collection
{
  NONE,
  UNIFIED,
  SPLIT,
};

// One optimization of every given constraint (optimizePoseGraph adds the
// loop pruning on top).
inline OptimizationResult optimizePoseGraphOnce(
  const std::vector<SubmapNode> & submaps,
  const std::vector<LoopConstraint> & loop_constraints,
  const std::vector<ImuRotationConstraint> & imu_constraints,
  const std::vector<GnssConstraint> & gnss_constraints,
  const AdjacentEdgeConfig & adjacent_cfg,
  const LoopEdgeConfig & loop_cfg,
  const ImuEdgeConfig & imu_cfg,
  Chi2Collection chi2_collection,
  // When GNSS anchors provide the gauge, release vertex 0 so the graph can
  // settle into the anchor (ENU) frame; the historical default pins it.
  bool fix_first_vertex = true,
  int iterations = 10,
  const std::vector<PlaneRevisitConstraint> & plane_constraints = {},
  // A tracking graph can prepend fixed reference submaps before its active session.
  std::size_t fixed_prefix = 0,
  // Also compute each submap's marginal covariance (OptimizationResult::marginal_covariances).
  // Off by default: it costs one more linearization and a sparse solve per submap, and the
  // optimized poses are the same either way.
  bool compute_marginals = false,
  const SolverConfig & solver_cfg = {},
  const std::vector<RegistrationConstraint> & registration_constraints = {})
{
  g2o::SparseOptimizer optimizer;
  optimizer.setVerbose(false);
  std::unique_ptr<g2o::BlockSolver_6_3::LinearSolverType> linear_solver =
    std::make_unique<g2o::LinearSolverEigen<g2o::BlockSolver_6_3::PoseMatrixType>>();
  g2o::OptimizationAlgorithmLevenberg * solver = new g2o::OptimizationAlgorithmLevenberg(
    std::make_unique<g2o::BlockSolver_6_3>(std::move(linear_solver)));
  if (solver_cfg.initial_damping > 0.0) {
    solver->setUserLambdaInit(solver_cfg.initial_damping);
  }
  optimizer.setAlgorithm(solver);

  const int submaps_size = static_cast<int>(submaps.size());
  // The weak edges across an odometry break leave the segment after it nearly free, and
  // Levenberg-Marquardt needs more steps to move it a few metres; a graph without a break keeps
  // the requested count (LM stops early once converged either way).
  for (const SubmapNode & submap : submaps) {
    if (submap.odometry_break_before) {
      iterations = std::max(iterations, 50);
      break;
    }
  }
  std::vector<g2o::EdgeSE3 *> adjacent_edges;
  int session_first = 0;
  int last_break = -1;
  for (int i = 0; i < submaps_size; i++) {
    if (submaps[i].session_start) {session_first = i;}
    if (submaps[i].odometry_break_before) {last_break = i;}
    const Eigen::Isometry3d & pose = submaps[i].pose;

    g2o::VertexSE3 * vertex_se3 = new g2o::VertexSE3();
    vertex_se3->setId(i);
    vertex_se3->setEstimate(submaps[i].has_estimate ? submaps[i].estimate : pose);
    if ((i == 0 && fix_first_vertex) || static_cast<std::size_t>(i) < fixed_prefix) {
      vertex_se3->setFixed(true);
    }
    optimizer.addVertex(vertex_se3);

    if (i > session_first) {
      const int start_idx =
        std::max(session_first, i - adjacent_cfg.num_adjacent_pose_constraints);
      for (int pre_idx = start_idx; pre_idx < i; pre_idx++) {
        const Eigen::Isometry3d & pre_pose = submaps[pre_idx].pose;
        Eigen::Isometry3d relative_pose = pre_pose.inverse() * pose;

        int separation = 0;
        for (int k = pre_idx + 1; k <= i; ++k) {
          separation += submaps[k].odometry_steps;
        }
        const double sep_d = static_cast<double>(separation);
        Eigen::Matrix<double, 6, 6> info_mat = Eigen::Matrix<double, 6, 6>::Zero();
        if (adjacent_cfg.split_trans_rot) {
          const double w_trans = adjacent_cfg.info_weight_trans / sep_d;
          const double w_rot = adjacent_cfg.info_weight_rot / sep_d;
          info_mat.topLeftCorner<3, 3>().diagonal().setConstant(w_trans);
          info_mat.bottomRightCorner<3, 3>().diagonal().setConstant(w_rot);
        } else {
          const double edge_weight = adjacent_cfg.info_weight / sep_d;
          info_mat = Eigen::Matrix<double, 6, 6>::Identity() * edge_weight;
        }
        const degeneracy::AdjacentEdgeCovarianceWeightingResult covariance_weighting =
          degeneracy::weightAdjacentEdgeFromCovariance(
          info_mat, submaps[i].odometry_covariance, adjacent_cfg.covariance_weighting,
          pose.linear().transpose());
        info_mat = covariance_weighting.information;
        if (pre_idx < last_break) {
          info_mat *= adjacent_cfg.break_info_scale;
        }
        g2o::EdgeSE3 * edge_se3 = new g2o::EdgeSE3();
        edge_se3->setMeasurement(relative_pose);
        edge_se3->setInformation(info_mat);
        edge_se3->vertices()[0] = optimizer.vertex(pre_idx);
        edge_se3->vertices()[1] = optimizer.vertex(i);
        optimizer.addEdge(edge_se3);
        adjacent_edges.push_back(edge_se3);
      }
    }
  }

  /* IMU rotation constraint edges */
  for (const auto & imu_constraint : imu_constraints) {
    g2o::EdgeSE3 * edge_se3 = new g2o::EdgeSE3();
    edge_se3->setMeasurement(imu_constraint.measurement);

    Eigen::Matrix<double, 6, 6> imu_info = Eigen::Matrix<double, 6, 6>::Zero();
    // g2o EdgeSE3 error order is (x, y, z, qx, qy, qz) — translation first
    // (toVectorMQT, isometry3d_mappings.h). Rotation weights go on the
    // rotation block (3..5); translation stays zero on purpose (no trust in
    // IMU double integration).
    imu_info(3, 3) = imu_cfg.info_roll_pitch;  // qx ~ roll
    imu_info(4, 4) = imu_cfg.info_roll_pitch;  // qy ~ pitch
    imu_info(5, 5) = imu_cfg.info_yaw;         // qz ~ yaw
    edge_se3->setInformation(imu_info);

    edge_se3->vertices()[0] = optimizer.vertex(imu_constraint.from);
    edge_se3->vertices()[1] = optimizer.vertex(imu_constraint.to);
    optimizer.addEdge(edge_se3);
  }

  /* loop edges */
  const auto loop_kernel_type =
    graphslam::robust::parseLoopEdgeKernelType(loop_cfg.robust_kernel_type);
  for (const auto & loop_constraint : loop_constraints) {
    g2o::EdgeSE3 * edge_se3 = new g2o::EdgeSE3();
    edge_se3->setMeasurement(loop_constraint.relative_pose);
    edge_se3->setInformation(loopEdgeInformation(loop_cfg, loop_constraint));
    if (!loop_constraint.trusted) {
      edge_se3->setRobustKernel(
        graphslam::robust::makeLoopEdgeKernel(
          loop_kernel_type, loop_cfg.robust_kernel_delta));
    }
    edge_se3->vertices()[0] = optimizer.vertex(loop_constraint.from);
    edge_se3->vertices()[1] = optimizer.vertex(loop_constraint.to);
    optimizer.addEdge(edge_se3);
  }

  /* Overlapping submaps (joint registration). The robust kernel is on their points already. */
  for (const RegistrationConstraint & constraint : registration_constraints) {
    g2o::EdgeSE3 * edge_se3 = new g2o::EdgeSE3();
    edge_se3->setMeasurement(constraint.relative_pose);
    edge_se3->setInformation(constraint.information);
    edge_se3->vertices()[0] = optimizer.vertex(constraint.from);
    edge_se3->vertices()[1] = optimizer.vertex(constraint.to);
    optimizer.addEdge(edge_se3);
  }

  /* Structural plane re-observation edges. */
  std::vector<PlaneRevisitEdge *> plane_edges;
  for (const auto & constraint : plane_constraints) {
    if (constraint.from < 0 || constraint.to < 0 ||
      constraint.from >= submaps_size || constraint.to >= submaps_size ||
      constraint.from == constraint.to)
    {
      continue;
    }
    PlaneRevisitEdge * edge = new PlaneRevisitEdge();
    edge->setMeasurement(constraint.measurement);
    Eigen::Matrix4d information = Eigen::Matrix4d::Zero();
    information.topLeftCorner<3, 3>().diagonal().setConstant(
      std::max(0.0, constraint.normal_info_weight));
    information(3, 3) = std::max(0.0, constraint.offset_info_weight);
    edge->setInformation(information);
    if (constraint.robust_kernel_delta > 0.0) {
      auto * kernel = new g2o::RobustKernelHuber();
      kernel->setDelta(constraint.robust_kernel_delta);
      edge->setRobustKernel(kernel);
    }
    edge->vertices()[0] = optimizer.vertex(constraint.from);
    edge->vertices()[1] = optimizer.vertex(constraint.to);
    optimizer.addEdge(edge);
    edge->computeError();
    plane_edges.push_back(edge);
  }
  double plane_chi2_before = 0.0;
  for (auto * edge : plane_edges) {
    plane_chi2_before += edge->chi2();
  }

  /* Absolute roll/pitch priors (gravity-aligned odometry) */
  for (int i = 0; i < submaps_size; i++) {
    if (!(submaps[i].gravity_prior_info > 0.0)) {continue;}
    if (i == 0 && fix_first_vertex) {continue;}
    auto * edge = new GravityPriorEdge();
    edge->setMeasurement(submaps[i].gravity_up_body.normalized());
    edge->setInformation(
      Eigen::Matrix3d::Identity() * submaps[i].gravity_prior_info);
    edge->vertices()[0] = optimizer.vertex(i);
    optimizer.addEdge(edge);
  }

  /* GNSS position anchors */
  int gnss_edges_added = 0;
  for (const auto & gnss_constraint : gnss_constraints) {
    const int gnss_vertex_id = submaps_size + gnss_edges_added;
    g2o::VertexSE3 * gnss_vertex = new g2o::VertexSE3();
    gnss_vertex->setId(gnss_vertex_id);
    Eigen::Isometry3d gnss_pose = Eigen::Isometry3d::Identity();
    gnss_pose.translation() = gnss_constraint.position;
    gnss_vertex->setEstimate(gnss_pose);
    gnss_vertex->setFixed(true);
    optimizer.addVertex(gnss_vertex);

    g2o::EdgeSE3 * edge = new g2o::EdgeSE3();
    Eigen::Matrix<double, 6, 6> gnss_info = Eigen::Matrix<double, 6, 6>::Zero();
    // g2o EdgeSE3 error order is (x, y, z, qx, qy, qz) — translation first —
    // so the position weights go on the translation block (0..2); rotation
    // stays unconstrained (GNSS carries no orientation).
    const Eigen::Matrix3d info_enu = gnss_constraint.info_diag.asDiagonal();
    if (gnss_constraint.antenna_offset.isZero()) {
      // anchor -> submap: the error is the submap origin minus the anchor, in ENU.
      edge->setMeasurement(Eigen::Isometry3d::Identity());
      gnss_info.block<3, 3>(0, 0) = info_enu;
      edge->vertices()[0] = gnss_vertex;
      edge->vertices()[1] = optimizer.vertex(gnss_constraint.submap_index);
    } else {
      // submap -> anchor with the antenna offset as the measurement: the error
      // is R^T (anchor - (t + R offset)), the antenna miss in the submap
      // frame, so the ENU weights are rotated into that frame (with the
      // submap's initial rotation; the graph only nudges it).
      Eigen::Isometry3d antenna = Eigen::Isometry3d::Identity();
      antenna.translation() = gnss_constraint.antenna_offset;
      edge->setMeasurement(antenna);
      const Eigen::Matrix3d R = submaps[gnss_constraint.submap_index].pose.linear();
      gnss_info.block<3, 3>(0, 0) = R.transpose() * info_enu * R;
      edge->vertices()[0] = optimizer.vertex(gnss_constraint.submap_index);
      edge->vertices()[1] = gnss_vertex;
    }
    edge->setInformation(gnss_info);
    if (gnss_constraint.robust_kernel_delta > 0.0) {
      g2o::RobustKernelHuber * kernel = new g2o::RobustKernelHuber();
      kernel->setDelta(gnss_constraint.robust_kernel_delta);
      edge->setRobustKernel(kernel);
    }
    optimizer.addEdge(edge);
    gnss_edges_added++;
  }

  optimizer.initializeOptimization();
  g2o::SparseOptimizerTerminateAction stop_when_converged;
  const bool stop_early = solver_cfg.min_relative_improvement > 0.0;
  if (stop_early) {
    stop_when_converged.setGainThreshold(solver_cfg.min_relative_improvement);
    stop_when_converged.setMaxIterations(iterations);
    optimizer.addPostIterationAction(&stop_when_converged);
  }
  optimizer.optimize(iterations);
  if (stop_early) {
    optimizer.removePostIterationAction(&stop_when_converged);
  }

  OptimizationResult result;
  if (solver_cfg.write_g2o) {
    std::ostringstream graph_stream;
    optimizer.save(graph_stream);
    result.pose_graph_g2o = graph_stream.str();
  }
  result.plane_revisit_edges = static_cast<int>(plane_edges.size());
  result.plane_revisit_chi2_before = plane_chi2_before;
  result.poses.reserve(submaps_size);
  for (int i = 0; i < submaps_size; i++) {
    g2o::VertexSE3 * vertex_se3 = static_cast<g2o::VertexSE3 *>(optimizer.vertex(i));
    result.poses.push_back(vertex_se3->estimate());
  }
  for (auto * edge : plane_edges) {
    edge->computeError();
    result.plane_revisit_chi2_after += edge->chi2();
  }

  if (compute_marginals) {
    // Re-linearize at the final estimate: the solver's last system was built
    // before the last update and carried Levenberg-Marquardt damping.
    auto * with_hessian =
      dynamic_cast<g2o::OptimizationAlgorithmWithHessian *>(optimizer.solver());
    std::vector<std::pair<int, int>> blocks;
    const int newest_h =
      submaps_size > 0 ? optimizer.vertex(submaps_size - 1)->hessianIndex() : -1;
    for (int i = 0; i < submaps_size; i++) {
      const int h = optimizer.vertex(i)->hessianIndex();
      if (h >= 0) {
        blocks.emplace_back(h, h);
        if (newest_h >= 0 && h != newest_h) {
          blocks.emplace_back(std::min(h, newest_h), std::max(h, newest_h));
        }
      }
    }
    result.marginal_covariances.assign(
      static_cast<std::size_t>(submaps_size), Eigen::Matrix<double, 6, 6>::Zero());
    if (with_hessian != nullptr) {
      optimizer.computeActiveErrors();
      g2o::SparseBlockMatrix<Eigen::MatrixXd> marginals;
      // BlockSolver::buildSystem returns false even when it built the system.
      with_hessian->solver().buildSystem();
      if (blocks.empty() || optimizer.computeMarginals(marginals, blocks))
      {
        result.marginals_valid = true;
        for (int i = 0; i < submaps_size; i++) {
          const int h = optimizer.vertex(i)->hessianIndex();
          if (h < 0) {
            continue;
          }
          const Eigen::MatrixXd * block = marginals.block(h, h);
          if (block == nullptr || block->rows() != 6 || block->cols() != 6) {
            result.marginals_valid = false;
            break;
          }
          const Eigen::Matrix<double, 6, 6> covariance = *block;
          result.marginal_covariances[static_cast<std::size_t>(i)] =
            0.5 * (covariance + covariance.transpose());
        }
        if (result.marginals_valid && newest_h >= 0) {
          result.newest_cross_covariances.assign(
            static_cast<std::size_t>(submaps_size), Eigen::Matrix<double, 6, 6>::Zero());
          for (int i = 0; i < submaps_size; i++) {
            const int h = optimizer.vertex(i)->hessianIndex();
            if (h < 0) {
              continue;
            }
            if (h == newest_h) {
              result.newest_cross_covariances[static_cast<std::size_t>(i)] =
                result.marginal_covariances[static_cast<std::size_t>(i)];
              continue;
            }
            const Eigen::MatrixXd * block = marginals.block(std::min(h, newest_h),
                std::max(h, newest_h));
            if (block == nullptr || block->rows() != 6 || block->cols() != 6) {
              result.newest_cross_covariances.clear();
              break;
            }
            // The block is Cov(x_min, x_max); Cov(x_i, x_newest) is it or its transpose.
            result.newest_cross_covariances[static_cast<std::size_t>(i)] =
              h < newest_h ? Eigen::Matrix<double, 6, 6>(*block) :
              Eigen::Matrix<double, 6, 6>(block->transpose());
          }
        }
      }
    }
    if (!result.marginals_valid) {
      result.marginal_covariances.clear();
      result.newest_cross_covariances.clear();
    }
  }

  if (chi2_collection == Chi2Collection::SPLIT) {
    result.adjacent_trans_chi2.reserve(adjacent_edges.size());
    result.adjacent_rot_chi2.reserve(adjacent_edges.size());
    for (auto * e : adjacent_edges) {
      e->computeError();
      const auto err = e->error();
      const Eigen::Matrix<double, 6, 6> info = e->information();
      const double w_t = info(0, 0);
      const double w_r = info(3, 3);
      const double trans = w_t * err.template head<3>().squaredNorm();
      const double rot = w_r * err.template tail<3>().squaredNorm();
      if (std::isfinite(trans)) {
        result.adjacent_trans_chi2.push_back(trans);
      }
      if (std::isfinite(rot)) {
        result.adjacent_rot_chi2.push_back(rot);
      }
    }
  } else if (chi2_collection == Chi2Collection::UNIFIED) {
    result.adjacent_chi2.reserve(adjacent_edges.size());
    for (auto * e : adjacent_edges) {
      e->computeError();
      const double v = e->chi2();
      if (std::isfinite(v)) {
        result.adjacent_chi2.push_back(v);
      }
    }
  }

  return result;
}

// optimizePoseGraphOnce, plus LoopEdgeConfig::prune_inconsistent.
inline OptimizationResult optimizePoseGraph(
  const std::vector<SubmapNode> & submaps,
  const std::vector<LoopConstraint> & loop_constraints,
  const std::vector<ImuRotationConstraint> & imu_constraints,
  const std::vector<GnssConstraint> & gnss_constraints,
  const AdjacentEdgeConfig & adjacent_cfg,
  const LoopEdgeConfig & loop_cfg,
  const ImuEdgeConfig & imu_cfg,
  Chi2Collection chi2_collection,
  bool fix_first_vertex = true,
  int iterations = 10,
  const std::vector<PlaneRevisitConstraint> & plane_constraints = {},
  std::size_t fixed_prefix = 0,
  bool compute_marginals = false,
  const SolverConfig & solver_cfg = {})
{
  const auto run = [&](const std::vector<int> & active, bool marginals) {
      std::vector<LoopConstraint> loops;
      loops.reserve(active.size());
      for (const int index : active) {
        loops.push_back(loop_constraints[static_cast<std::size_t>(index)]);
      }
      return optimizePoseGraphOnce(
        submaps, loops, imu_constraints, gnss_constraints, adjacent_cfg, loop_cfg, imu_cfg,
        chi2_collection, fix_first_vertex, iterations, plane_constraints, fixed_prefix,
        marginals, solver_cfg);
    };
  const bool prune = loop_cfg.prune_inconsistent && loop_cfg.prune_max_rounds > 0 &&
    loop_cfg.prune_max_translation > 0.0 && loop_cfg.prune_max_rotation_deg > 0.0 &&
    loop_constraints.size() >= 2;
  if (!prune) {
    return optimizePoseGraphOnce(
      submaps, loop_constraints, imu_constraints, gnss_constraints, adjacent_cfg, loop_cfg,
      imu_cfg, chi2_collection, fix_first_vertex, iterations, plane_constraints, fixed_prefix,
      compute_marginals, solver_cfg);
  }
  std::vector<int> active(loop_constraints.size());
  for (std::size_t i = 0; i < active.size(); ++i) {
    active[i] = static_cast<int>(i);
  }
  OptimizationResult current = run(active, false);
  std::vector<int> pruned;
  for (int round = 0; round < loop_cfg.prune_max_rounds && active.size() >= 2; ++round) {
    // The loop furthest outside the limits (the first of equals, so runs repeat exactly).
    std::size_t worst = active.size();
    double worst_excess = 1.0;
    for (std::size_t k = 0; k < active.size(); ++k) {
      if (loop_constraints[static_cast<std::size_t>(active[k])].trusted) {
        continue;
      }
      const double excess = loopResidualExcess(
        loopResidual(current.poses, loop_constraints[static_cast<std::size_t>(active[k])]),
        loop_cfg);
      if (excess > worst_excess) {
        worst_excess = excess;
        worst = k;
      }
    }
    if (worst == active.size()) {
      break;
    }
    std::vector<int> without = active;
    without.erase(without.begin() + static_cast<std::ptrdiff_t>(worst));
    OptimizationResult trial = run(without, false);
    bool supported = false;
    double others_worst = 0.0;
    for (const int index : without) {
      const double excess = loopResidualExcess(
        loopResidual(trial.poses, loop_constraints[static_cast<std::size_t>(index)]), loop_cfg);
      supported = supported || excess <= 1.0;
      others_worst = std::max(others_worst, excess);
    }
    const bool still_off = loopResidualExcess(
      loopResidual(trial.poses, loop_constraints[static_cast<std::size_t>(active[worst])]),
      loop_cfg) > 1.0;
    if (!supported || !still_off || !(others_worst < worst_excess)) {
      break;
    }
    pruned.push_back(active[worst]);
    active = without;
    current = std::move(trial);
  }
  if (compute_marginals) {
    current = run(active, true);
  }
  std::sort(pruned.begin(), pruned.end());
  current.pruned_loops = pruned;
  for (const int index : pruned) {
    const LoopConstraint & loop = loop_constraints[static_cast<std::size_t>(index)];
    current.pruned_loop_pairs.emplace_back(loop.from, loop.to);
  }
  return current;
}

// Whether the robust kernel holds back more than half of the loops at these poses: their chi2
// (information of loopEdgeInformation) is above robust_kernel_delta squared.
inline bool mostLoopsHeldBack(
  const std::vector<Eigen::Isometry3d> & poses,
  const std::vector<LoopConstraint> & loops, const LoopEdgeConfig & loop_cfg)
{
  const int count = static_cast<int>(poses.size());
  std::size_t checked = 0;
  std::size_t held_back = 0;
  for (const LoopConstraint & loop : loops) {
    if (loop.from < 0 || loop.to < 0 || loop.from >= count || loop.to >= count) {continue;}
    if (loop.trusted) {continue;}
    const Eigen::Isometry3d delta = loop.relative_pose.inverse() *
      (poses[static_cast<std::size_t>(loop.from)].inverse() *
      poses[static_cast<std::size_t>(loop.to)]);
    const Eigen::Matrix<double, 6, 1> error = g2o::internal::toVectorMQT(delta);
    const double chi2 = error.dot(loopEdgeInformation(loop_cfg, loop) * error);
    ++checked;
    if (!(chi2 <= loop_cfg.robust_kernel_delta * loop_cfg.robust_kernel_delta)) {++held_back;}
  }
  return 2 * held_back > checked;
}

// optimizePoseGraph for odometry whose accuracy is not known beforehand. Fixed weights that suit
// accurate odometry are far too stiff once it has drifted: a loop that is metres away from it then
// looks like an outlier, and the robust kernel takes most of its pull. So, while more than half
// of the loops are held back that way, the odometry's information is divided by ten, up to
// max_steps times. One wrong loop among right ones changes nothing, and a graph whose loops
// already fit is optimized once, with the given weights. If the loops still do not fit (they
// contradict each other, or ask for more drift than the odometry can have), the poses are those
// of the given weights. That is what max_steps is for: a lone wrong loop has no other to
// contradict it. In simulation true loops needed one step at a drift of 2 deg/100 m and two at
// 8 deg/100 m; a lone loop 10.7 m off on a real recording needed three.
inline OptimizationResult optimizePoseGraphSofteningOdometry(
  const std::vector<SubmapNode> & submaps,
  const std::vector<LoopConstraint> & loop_constraints,
  const std::vector<ImuRotationConstraint> & imu_constraints,
  const std::vector<GnssConstraint> & gnss_constraints,
  const AdjacentEdgeConfig & adjacent_cfg,
  const LoopEdgeConfig & loop_cfg,
  const ImuEdgeConfig & imu_cfg,
  bool fix_first_vertex = true,
  int iterations = 10,
  int max_steps = 2)
{
  const auto run = [&](double scale) {
      AdjacentEdgeConfig scaled = adjacent_cfg;
      scaled.info_weight *= scale;
      scaled.info_weight_trans *= scale;
      scaled.info_weight_rot *= scale;
      OptimizationResult result = optimizePoseGraph(
        submaps, loop_constraints, imu_constraints, gnss_constraints, scaled, loop_cfg, imu_cfg,
        Chi2Collection::NONE, fix_first_vertex, iterations);
      result.odometry_info_scale = scale;
      return result;
    };
  OptimizationResult given = run(1.0);
  if (!mostLoopsHeldBack(given.poses, loop_constraints, loop_cfg)) {
    return given;
  }
  double scale = 1.0;
  for (int step = 0; step < max_steps; ++step) {
    scale *= 0.1;
    OptimizationResult softer = run(scale);
    if (!mostLoopsHeldBack(softer.poses, loop_constraints, loop_cfg)) {
      return softer;
    }
  }
  return given;
}

}  // namespace pose_graph
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__POSE_GRAPH_OPTIMIZATION_HPP_
