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

#ifndef GRAPH_BASED_SLAM__BACKEND_CORE_HPP_
#define GRAPH_BASED_SLAM__BACKEND_CORE_HPP_

// The ROS-free, clock-free backend state (docs/roadmap/v0.6.md, Phase 2).
// This engine owns the four loop-closure descriptor databases and their
// submap-ingestion/search algorithms. GraphSlamApplication is the aggregate
// lifetime boundary: its private engine owns this state together with the
// registration, filters, verifier, scheduling and accepted graph. The contract:
// the same ordered submap sequence plus the same config produce the same
// state, independent of wall-clock timing. The shell supplies clouds via
// a provider callback, so message-vs-PCD-cache stays its concern.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <functional>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <pcl/common/transforms.h>  // NOLINT(build/include_order)
#include <pcl/filters/voxel_grid.h>  // NOLINT(build/include_order)
#include <pcl/kdtree/kdtree_flann.h>  // NOLINT(build/include_order)
#include <pcl/point_cloud.h>  // NOLINT(build/include_order)
#include <pcl/point_types.h>  // NOLINT(build/include_order)

#include <lidarslam_plugin_interfaces/registration.hpp>

#include "graph_based_slam/candidate_aggregator.hpp"
#include "graph_based_slam/coarse_alignment.hpp"
#include "graph_based_slam/floor_segmentation.hpp"
#include "graph_based_slam/keyframe_icp_loop.hpp"
#include "graph_based_slam/loop_edge_information.hpp"
#include "graph_based_slam/loop_edge_set.hpp"
#include "graph_based_slam/loop_verifier.hpp"
#include "graph_based_slam/low_overlap_loop.hpp"
#include "graph_based_slam/scan_context.hpp"
#include "graph_based_slam/solid_descriptor.hpp"
#include "graph_based_slam/submap_bev_descriptor.hpp"
#include "graph_based_slam/target_cloud_cache.hpp"
#include "graph_based_slam/three_d_bbs_loop_verifier.hpp"
#include "graph_based_slam/triangle_descriptor.hpp"
#include "graph_based_slam/triangle_descriptor_database.hpp"

namespace graphslam
{
namespace backend_core
{

struct DescriptorConfig
{
  bool use_scan_context{false};
  bool use_bev_descriptor{false};
  bool use_solid_descriptor{false};
  bool use_triangle_descriptor{false};
  double bev_descriptor_grid_size_m{80.0};
  int bev_descriptor_grid_cells{40};
  int bev_descriptor_yaw_bins{24};
  std::string triangle_descriptor_keypoint_mode{"bev_max_height"};
  double triangle_descriptor_grid_size_m{60.0};
  int triangle_descriptor_grid_cells{100};
  double triangle_descriptor_min_salience_m{0.8};
  int triangle_descriptor_max_keypoints{40};
  double triangle_descriptor_edge_voxel_size_m{0.4};
  double triangle_descriptor_edge_neighbor_radius_m{1.0};
  int triangle_descriptor_edge_min_neighbors{6};
  double triangle_descriptor_edge_min_edgeness{0.5};
  double triangle_descriptor_edge_nms_radius_m{2.0};
  double triangle_descriptor_min_edge_m{2.0};
  double triangle_descriptor_max_edge_m{50.0};
  int triangle_descriptor_max_triangles{3000};
  double triangle_descriptor_edge_bin_m{0.5};
  double triangle_descriptor_quad_feature_bin_m{0.0};
};

// Pose and travel distance of one submap, pre-converted by the shell
// (tf2::fromMsg once per submap; translation() is bit-identical to the
// message position doubles).
struct SubmapMeta
{
  Eigen::Affine3d pose{Eigen::Affine3d::Identity()};
  double travel_distance{0.0};
  // A non-zero revision is required before a target aggregate can enter the
  // cache.  Shells must change it whenever the submap cloud content changes;
  // zero intentionally selects the historical uncached path.
  std::uint64_t content_revision{0};
  // The odometry failed just before this submap (SubmapNode::odometry_break_before); the live
  // shell's relocalization searches from here.
  bool odometry_break_before{false};
  // The submap left the map (drop_covered_submaps): never a loop candidate.
  bool dropped{false};
  // An independent height of this submap (barometric_height.hpp) [m], any datum. When every
  // submap of a query prefix has one, the multi-floor gate segments floors on it instead of the
  // pose height.
  bool has_height_observation{false};
  double height_observation_m{0.0};
};

// The positions the multi-floor gate segments floors on: the stored positions, with the height
// replaced by the height observations (anchored at submap 0's pose height) when every submap up
// to latest_idx has one.
inline std::vector<Eigen::Vector3d> floorSegmentationPositions(
  const std::vector<SubmapMeta> & submaps, int latest_idx)
{
  std::vector<Eigen::Vector3d> positions;
  if (latest_idx < 0 || submaps.empty()) {
    return positions;
  }
  const int last = std::min(latest_idx, static_cast<int>(submaps.size()) - 1);
  bool all_heights = true;
  for (int i = 0; i <= last; ++i) {
    all_heights = all_heights && submaps[i].has_height_observation;
  }
  positions.reserve(static_cast<std::size_t>(last) + 1);
  for (int i = 0; i <= last; ++i) {
    Eigen::Vector3d p = submaps[i].pose.translation();
    if (all_heights) {
      p.z() = submaps[0].pose.translation().z() +
        (submaps[i].height_observation_m - submaps[0].height_observation_m);
    }
    positions.push_back(p);
  }
  return positions;
}

// The independent heights began with submap 0 but submap idx has none: its sensor stalls or has
// stopped. Its floor is then unknown (an elevator ride may have gone unseen), and the pose heights
// floorSegmentationPositions falls back to could put it on any floor, so the multi-floor gate lets
// it close no loop.
inline bool heightObservationLost(const std::vector<SubmapMeta> & submaps, int idx)
{
  return idx > 0 && idx < static_cast<int>(submaps.size()) &&
         submaps.front().has_height_observation && !submaps[idx].has_height_observation;
}

struct LoopEdgeProposal
{
  bool found{false};
  std::pair<int, int> pair_id{-1, -1};
  Eigen::Isometry3d relative_pose{Eigen::Isometry3d::Identity()};
  double fitness_score{0.0};
  // Which candidate source proposed it (for display; the graph does not use it).
  loop_verifier::LoopCandidate::Source source{loop_verifier::LoopCandidate::Source::DISTANCE};
  // Information of relative_pose exp([w; v]) from the registration's
  // Hessian, when the registration reports a covariance.
  bool registration_information_valid{false};
  Eigen::Matrix<double, 6, 6> registration_information{Eigen::Matrix<double, 6, 6>::Zero()};
};

struct LoopSearchOutput
{
  LoopEdgeProposal proposal;
  std::vector<candidate_aggregator::LogLine> logs;
};

// Relocalization after an odometry failure (BackendCore::relocalizeSubmap):
// the submaps after a break are searched for globally in the map built
// before it with 3D-BBS (branch-and-bound over the whole rotation and a
// translation window), then refined with the loop registration.
struct RelocalizationConfig
{
  bool enable{false};
  // Submaps before the break whose stored position lies within this of the
  // query's are the target (the nearest max_target_submaps of them).
  double target_radius_m{40.0};
  int max_target_submaps{60};
  // 3D-BBS translation window around the query's stored position, per axis.
  double search_margin_m{15.0};
  // Source: the query submap and up to this many before it, after the break.
  int source_submap_num{3};
  // 3D-BBS acceptance (fraction of source points in occupied target voxels).
  double score_threshold_percentage{0.5};
  // After refinement, at least this fraction of the source must have a target
  // point within the loop gates' overlap_max_distance_m.
  double min_overlap_ratio{0.5};
  // And the refinement may not move the 3D-BBS pose by more than this [m] (3D-BBS works on
  // three_d_bbs_min_level_res voxels, and its heading steps move far points by more).
  double max_refinement_shift_m{3.0};
  // 0 = no timeout, so offline runs repeat exactly.
  int timeout_msec{0};
  // The shell tries this many submaps after a break before it gives up.
  int max_attempts{10};
};

struct LoopSearchConfig
{
  int search_submap_num{3};
  // This is the leaf size of the regular target/source voxel grid.  It is
  // part of the target-cache key; callers set it from the existing
  // voxel_leaf_size parameter without changing its default behavior.
  double target_voxel_leaf_size{0.2};
  bool prefer_scan_context_candidates{false};
  // When no candidate gives a loop, search the shifts within
  // aggregator.range_of_searching_loop_closure for the nearest distance candidate's place and
  // register again from there (coarse_alignment.hpp).
  bool coarse_alignment{false};
  bool use_3d_bbs_for_scan_context{false};
  // Off by default. With ScanContext on, each DISTANCE candidate takes its
  // heading from the two submaps' ScanContext alignment and registers from it
  // in the submap-local frames (with the distance search's clouds) instead of
  // from the stored world poses: a revisit the odometry has drifted away from
  // by more than NDT's reach, but still within the search radius, then
  // closes. Its correction is checked with the descriptor caps (and the
  // drift gate). The descriptor gives no translation, so that start puts one
  // submap on top of the other: between two that are metres apart (parallel
  // aisles) the registration can settle metres off with an acceptable fitness.
  // The candidate therefore registers from the stored poses first, with the
  // generic caps, and from the descriptor only if that fails a gate. (The
  // fitness does not tell the two apart: a wrong pose can have the better one.)
  bool scan_context_yaw_for_distance_candidates{false};
  int three_d_bbs_source_submap_num{2};
  int three_d_bbs_target_submap_radius{1};
  double three_d_bbs_voxel_leaf_size{1.0};
  double three_d_bbs_min_level_res{1.0};
  int three_d_bbs_max_level{3};
  double three_d_bbs_score_threshold_percentage{0.25};
  int three_d_bbs_timeout_msec{50};
  int three_d_bbs_num_threads{0};
  double three_d_bbs_translation_search_margin_m{15.0};
  double three_d_bbs_roll_pitch_search_deg{10.0};
  double three_d_bbs_yaw_search_deg{180.0};
  // Off by default. Registers and verifies the candidates with low_overlap_loop.hpp instead of the
  // registration plugin and the gates: for places seen again from where little of the view is
  // shared. The submap clouds must have the sensor at their origin (its rays are the evidence).
  bool low_overlap_loop_closure{false};
  low_overlap_loop::Config low_overlap;
  // Off by default. Registers and verifies the nearest distance candidate with
  // keyframe_icp_loop.hpp instead; low_overlap_loop_closure goes first if both are on.
  bool keyframe_icp_loop_closure{false};
  keyframe_icp_loop::Config keyframe_icp;
  candidate_aggregator::Config aggregator;
  loop_verifier::GateConfig gates;
  RelocalizationConfig relocalization;
  // Off by default. Segments the submap trajectory into floors
  // (floor_segmentation.hpp, after StrataSLAM's floor manager) on every loop
  // search and drops candidates on another floor than the query before any
  // registration: look-alike storeys may not close a loop with each other. Relocalization
  // takes its target submaps from the query's floor only.
  bool multi_floor_loop_gate{false};
  floor_segmentation::FloorSegmentationConfig floor_segmentation;
};

// Registration output is already expressed in the target/world frame.
// Measure how much of that aligned source has actual target support instead
// of relying only on the registration optimizer's aggregate fitness score.
struct RegistrationOverlapMetrics
{
  double source_to_target {0.0};
  double target_to_source {0.0};
  double harmonic_mean {0.0};
  double source_support_rmse_m {0.0};
  double source_support_p90_m {0.0};
};

struct DirectedOverlapMetrics
{
  double ratio {0.0};
  double support_rmse_m {0.0};
  double support_p90_m {0.0};
};

inline pcl::PointCloud<pcl::PointXYZI>::Ptr finiteCloud(
  const pcl::PointCloud<pcl::PointXYZI> & cloud)
{
  pcl::PointCloud<pcl::PointXYZI>::Ptr finite(new pcl::PointCloud<pcl::PointXYZI>);
  finite->reserve(cloud.size());
  for (const auto & point : cloud) {
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
      finite->push_back(point);
    }
  }
  return finite;
}

inline DirectedOverlapMetrics directedOverlapMetrics(
  const pcl::PointCloud<pcl::PointXYZI>::ConstPtr & query,
  const pcl::PointCloud<pcl::PointXYZI>::ConstPtr & reference,
  double max_distance_m)
{
  DirectedOverlapMetrics metrics;
  if (!query || !reference || query->empty() || reference->empty() || max_distance_m <= 0.0) {
    return metrics;
  }
  pcl::KdTreeFLANN<pcl::PointXYZI> reference_tree;
  reference_tree.setInputCloud(reference);
  const float max_distance_squared = static_cast<float>(max_distance_m * max_distance_m);
  std::vector<int> neighbor_index(1);
  std::vector<float> neighbor_distance_squared(1);
  std::vector<double> matched_distance_squared;
  matched_distance_squared.reserve(query->size());
  for (const auto & point : *query) {
    if (
      reference_tree.nearestKSearch(point, 1, neighbor_index, neighbor_distance_squared) > 0 &&
      neighbor_distance_squared[0] <= max_distance_squared)
    {
      matched_distance_squared.push_back(neighbor_distance_squared[0]);
    }
  }
  metrics.ratio =
    static_cast<double>(matched_distance_squared.size()) / static_cast<double>(query->size());
  if (matched_distance_squared.empty()) {
    return metrics;
  }
  double sum_squared = 0.0;
  for (const double distance_squared : matched_distance_squared) {
    sum_squared += distance_squared;
  }
  metrics.support_rmse_m =
    std::sqrt(sum_squared / static_cast<double>(matched_distance_squared.size()));
  const std::size_t p90_index =
    (9 * matched_distance_squared.size() + 9) / 10 - 1;
  std::nth_element(
    matched_distance_squared.begin(),
    matched_distance_squared.begin() + static_cast<std::ptrdiff_t>(p90_index),
    matched_distance_squared.end());
  metrics.support_p90_m = std::sqrt(matched_distance_squared[p90_index]);
  return metrics;
}

inline double directedOverlapRatio(
  const pcl::PointCloud<pcl::PointXYZI>::ConstPtr & query,
  const pcl::PointCloud<pcl::PointXYZI>::ConstPtr & reference,
  double max_distance_m)
{
  return directedOverlapMetrics(query, reference, max_distance_m).ratio;
}

inline RegistrationOverlapMetrics registrationOverlapMetrics(
  const pcl::PointCloud<pcl::PointXYZI> & aligned_source,
  const pcl::PointCloud<pcl::PointXYZI> & target,
  double max_distance_m,
  bool compute_reverse = true)
{
  RegistrationOverlapMetrics metrics;
  if (aligned_source.empty() || target.empty() || max_distance_m <= 0.0) {
    return metrics;
  }
  const auto finite_source = finiteCloud(aligned_source);
  const auto finite_target = finiteCloud(target);
  const DirectedOverlapMetrics forward =
    directedOverlapMetrics(finite_source, finite_target, max_distance_m);
  metrics.source_to_target = forward.ratio;
  metrics.source_support_rmse_m = forward.support_rmse_m;
  metrics.source_support_p90_m = forward.support_p90_m;
  if (!compute_reverse) {
    return metrics;
  }
  metrics.target_to_source = directedOverlapRatio(finite_target, finite_source, max_distance_m);
  const double sum = metrics.source_to_target + metrics.target_to_source;
  if (sum > 0.0) {
    metrics.harmonic_mean =
      2.0 * metrics.source_to_target * metrics.target_to_source / sum;
  }
  return metrics;
}

inline double registrationOverlapRatio(
  const pcl::PointCloud<pcl::PointXYZI> & aligned_source,
  const pcl::PointCloud<pcl::PointXYZI> & target,
  double max_distance_m)
{
  return registrationOverlapMetrics(aligned_source, target, max_distance_m).source_to_target;
}

// Backend-owned loop-closure state. Single-threaded by contract: the owning
// GraphSlamApplication serializes access, while the ROS shell only coalesces
// notifications from a potentially multi-threaded executor.
class BackendCore
{
public:
  using CloudPtr = pcl::PointCloud<pcl::PointXYZI>::Ptr;
  // Returns the voxel-filtered aggregate of the submap at idx and its
  // recent neighbors, expressed in that submap's local frame.
  using LocalSubmapProvider = std::function<CloudPtr(int idx)>;

  void configure(const DescriptorConfig & config)
  {
    config_ = config;
    target_cloud_cache_.clear();
    bev_descriptor_db_.configure(
      config.bev_descriptor_grid_size_m,
      config.bev_descriptor_grid_cells,
      config.bev_descriptor_yaw_bins);
  }

  // Keep every enabled descriptor database aligned 1:1 with submap
  // indices, computing descriptors for indices that arrived since the
  // last call. Each database family queries the provider independently
  // (historical behavior; the provider result is deterministic, so the
  // recompute is byte-identical).
  void ingestDescriptors(int num_submaps, const LocalSubmapProvider & provider)
  {
    if (config_.use_scan_context && scan_context_db_.nextSubmapIndex() < num_submaps) {
      for (int idx = scan_context_db_.nextSubmapIndex(); idx < num_submaps; ++idx) {
        const auto filtered_aggregated_cloud = provider(idx);
        if (filtered_aggregated_cloud->empty()) {
          scan_context_db_.add(
            idx, ScanContext::Descriptor::Zero(
              ScanContext::NUM_RINGS,
              ScanContext::NUM_SECTORS));
          continue;
        }
        scan_context_db_.add(idx, ScanContext::computeDescriptor(filtered_aggregated_cloud));
      }
    }

    if (config_.use_bev_descriptor && bev_descriptor_db_.nextSubmapIndex() < num_submaps) {
      for (int idx = bev_descriptor_db_.nextSubmapIndex(); idx < num_submaps; ++idx) {
        const auto filtered_aggregated_cloud = provider(idx);
        bev_descriptor_db_.add(
          idx,
          SubmapBEVDescriptor::computeDescriptor(
            filtered_aggregated_cloud,
            config_.bev_descriptor_grid_size_m,
            config_.bev_descriptor_grid_cells));
      }
    }
    if (config_.use_solid_descriptor && solid_descriptor_db_.nextSubmapIndex() < num_submaps) {
      for (int idx = solid_descriptor_db_.nextSubmapIndex(); idx < num_submaps; ++idx) {
        const auto filtered_aggregated_cloud = provider(idx);
        solid_descriptor_db_.add(
          idx,
          SolidDescriptor::computeDescriptor(filtered_aggregated_cloud));
      }
    }
    if (config_.use_triangle_descriptor && triangle_next_submap_idx_ < num_submaps) {
      triangle::KeypointExtractionConfig kp_cfg;
      if (config_.triangle_descriptor_keypoint_mode == "edge_3d") {
        kp_cfg.mode = triangle::KeypointMode::EDGE_3D;
      } else {
        kp_cfg.mode = triangle::KeypointMode::BEV_MAX_HEIGHT;
      }
      kp_cfg.grid_size_m = config_.triangle_descriptor_grid_size_m;
      kp_cfg.grid_cells = config_.triangle_descriptor_grid_cells;
      kp_cfg.min_salience_m = static_cast<float>(config_.triangle_descriptor_min_salience_m);
      kp_cfg.max_keypoints = config_.triangle_descriptor_max_keypoints;
      kp_cfg.edge_voxel_size_m =
        static_cast<float>(config_.triangle_descriptor_edge_voxel_size_m);
      kp_cfg.edge_neighbor_radius_m =
        static_cast<float>(config_.triangle_descriptor_edge_neighbor_radius_m);
      kp_cfg.edge_min_neighbors = config_.triangle_descriptor_edge_min_neighbors;
      kp_cfg.edge_min_edgeness =
        static_cast<float>(config_.triangle_descriptor_edge_min_edgeness);
      kp_cfg.edge_nms_radius_m =
        static_cast<float>(config_.triangle_descriptor_edge_nms_radius_m);
      triangle::TriangleBuildConfig build_cfg;
      build_cfg.min_edge_m = static_cast<float>(config_.triangle_descriptor_min_edge_m);
      build_cfg.max_edge_m = static_cast<float>(config_.triangle_descriptor_max_edge_m);
      build_cfg.max_triangles = config_.triangle_descriptor_max_triangles;
      triangle::HashConfig hash_cfg;
      hash_cfg.edge_bin_m = static_cast<float>(config_.triangle_descriptor_edge_bin_m);
      hash_cfg.quad_feature_bin_m =
        static_cast<float>(config_.triangle_descriptor_quad_feature_bin_m);
      for (int idx = triangle_next_submap_idx_; idx < num_submaps; ++idx) {
        const auto filtered_aggregated_cloud = provider(idx);
        std::vector<triangle::Keypoint> kps;
        std::vector<triangle::TriangleDescriptor> tris;
        if (filtered_aggregated_cloud && !filtered_aggregated_cloud->empty()) {
          kps = triangle::extractKeypoints(*filtered_aggregated_cloud, kp_cfg);
          tris = triangle::buildTriangles(kps, build_cfg);
        }
        candidate_aggregator::TriangleSubmapFeatures entry;
        entry.keypoints = kps;
        entry.triangles = tris;
        triangle_per_submap_.push_back(entry);
        triangle_db_.addSubmap(idx, kps, tris, hash_cfg);
      }
      triangle_next_submap_idx_ = num_submaps;
    }
  }

  // The candidates judged by low_overlap_loop.hpp (LoopSearchConfig::low_overlap_loop_closure);
  // the accepted one with the highest score becomes the proposal.
  static void searchLowOverlapLoop(
    const std::vector<SubmapMeta> & submaps, int latest_idx,
    const std::vector<loop_verifier::LoopCandidate> & candidates,
    const LoopSearchConfig & search_config, const LocalSubmapProvider & raw_cloud_provider,
    LoopSearchOutput & output)
  {
    const auto addScan = [&](int index, std::vector<low_overlap_loop::Scan> & scans) {
        const CloudPtr cloud = raw_cloud_provider(index);
        if (!cloud || cloud->empty()) {
          return;
        }
        low_overlap_loop::Scan scan;
        scan.pose = Eigen::Isometry3d(submaps[index].pose.matrix());
        scan.points.reserve(cloud->size());
        for (const auto & p : *cloud) {
          scan.points.emplace_back(p.x, p.y, p.z);
        }
        scans.push_back(std::move(scan));
      };
    std::vector<low_overlap_loop::Scan> source;
    std::vector<int> tried;
    low_overlap_loop::Result best;
    for (const auto & candidate : candidates) {
      if (candidate.index < 0 || candidate.index >= latest_idx ||
        std::find(tried.begin(), tried.end(), candidate.index) != tried.end())
      {
        continue;
      }
      tried.push_back(candidate.index);
      const int first_source = std::max(0, latest_idx - search_config.search_submap_num + 1);
      if (source.empty()) {
        addScan(latest_idx, source);
        if (source.empty()) {
          return;
        }
        for (int i = latest_idx - 1; i >= first_source; --i) {
          addScan(i, source);
        }
      }
      std::vector<low_overlap_loop::Scan> target;
      for (int i = std::max(0, candidate.index - search_config.search_submap_num);
        i <= std::min(first_source - 1, candidate.index + search_config.search_submap_num); ++i)
      {
        addScan(i, target);
      }
      const double travel =
        submaps[latest_idx].travel_distance - submaps[candidate.index].travel_distance;
      const low_overlap_loop::Result result =
        low_overlap_loop::closeLoop(source, target, travel, search_config.low_overlap);
      std::ostringstream line;
      line << "low_overlap_loop " << candidate.index << " -> " << latest_idx << ": "
           << low_overlap_loop::verdictName(result.verdict) << " matched:" << result.matched
           << " contradicted:" << result.contradicted << " explained:" << result.explained
           << " runner_up:" << result.runner_up_ratio << " information_ratio:"
           << result.information_ratio << " rmse_m:" << result.rmse_m;
      output.logs.push_back({false, line.str()});
      if (!result.accepted() || (output.proposal.found && result.score <= best.score)) {
        continue;
      }
      best = result;
      output.proposal.found = true;
      output.proposal.pair_id = std::pair<int, int>(candidate.index, latest_idx);
      output.proposal.relative_pose = loop_verifier::composeLoopRelativePose(
        submaps[candidate.index].pose, submaps[latest_idx].pose,
        result.correction.matrix().cast<float>());
      // The graph weights a loop by 1 / fitness and replaces it by a neighbour with a lower one:
      // more shared surface makes a stronger edge.
      output.proposal.fitness_score = result.rmse_m * result.rmse_m + 20.0 / result.score;
      output.proposal.source = candidate.source;
    }
  }

  // The newest submap against the submaps around the nearest distance candidate, by
  // keyframe_icp_loop.hpp (LoopSearchConfig::keyframe_icp_loop_closure).
  static void searchKeyframeIcpLoop(
    const std::vector<SubmapMeta> & submaps, int latest_idx,
    const std::vector<loop_verifier::LoopCandidate> & candidates,
    const LoopSearchConfig & search_config, const LocalSubmapProvider & raw_cloud_provider,
    LoopSearchOutput & output)
  {
    const auto nearest = std::find_if(
      candidates.begin(), candidates.end(), [&](const loop_verifier::LoopCandidate & candidate) {
        return candidate.source == loop_verifier::LoopCandidate::Source::DISTANCE &&
               candidate.index >= 0 && candidate.index < latest_idx;
      });
    if (nearest == candidates.end()) {
      return;
    }
    const auto addPoints = [&](int index, keyframe_icp_loop::Points & points) {
        const CloudPtr cloud = raw_cloud_provider(index);
        if (!cloud) {
          return;
        }
        for (const auto & p : *cloud) {
          points.push_back(submaps[index].pose * Eigen::Vector3d(p.x, p.y, p.z));
        }
      };
    keyframe_icp_loop::Points keyframe, map;
    addPoints(latest_idx, keyframe);
    if (keyframe.empty()) {
      return;
    }
    const int width = search_config.keyframe_icp.submaps_each_side;
    for (int i = std::max(0, nearest->index - width);
      i <= std::min(latest_idx - 1, nearest->index + width); ++i)
    {
      // Not the road just travelled: the keyframe would be registered to itself.
      if (!submaps[i].dropped &&
        submaps[latest_idx].travel_distance - submaps[i].travel_distance >
        search_config.aggregator.distance_loop_closure)
      {
        addPoints(i, map);
      }
    }
    const keyframe_icp_loop::Result result =
      keyframe_icp_loop::closeLoop(keyframe, map, search_config.keyframe_icp);
    std::ostringstream line;
    line << "keyframe_icp_loop " << nearest->index << " -> " << latest_idx << ": "
         << (result.accepted ? "accepted" : "refused") << " fitness:" << result.fitness
         << " iterations:" << result.iterations;
    output.logs.push_back({false, line.str()});
    if (!result.accepted) {
      return;
    }
    output.proposal.found = true;
    output.proposal.pair_id = std::pair<int, int>(nearest->index, latest_idx);
    output.proposal.relative_pose = loop_verifier::composeLoopRelativePose(
      submaps[nearest->index].pose, submaps[latest_idx].pose,
      result.correction.matrix().cast<float>());
    output.proposal.fitness_score = result.fitness;
    output.proposal.source = nearest->source;
  }

  // The complete loop search for one query submap: candidate generation
  // (pure aggregator calls over the descriptor databases), registration
  // verification and best-candidate selection. Raw submap clouds come
  // from the provider (message vs PCD cache stays the shell's concern);
  // registration / voxel filter / 3D-BBS compute objects are borrowed from
  // the owning GraphSlamApplication engine for this synchronous operation.
  // Every operator-visible line is returned as a LogLine so the shell
  // emits byte-identical output.
  LoopSearchOutput searchLoopForSubmap(
    const std::vector<SubmapMeta> & submaps,
    int latest_idx,
    const LoopSearchConfig & search_config,
    const LocalSubmapProvider & raw_cloud_provider,
    lidarslam::plugins::registration::RegistrationPlugin & registration,
    pcl::VoxelGrid<pcl::PointXYZI> & voxelgrid,
    ThreeDBBSLoopVerifier & three_d_bbs_verifier)
  {
    using LoopCandidate = loop_verifier::LoopCandidate;
    using LoopCandidateResult = loop_verifier::LoopCandidateResult;

    LoopSearchOutput output;
    const int num_submaps = static_cast<int>(submaps.size());
    const Eigen::Affine3d & latest_affine = submaps[latest_idx].pose;

    const double latest_moving_distance = submaps[latest_idx].travel_distance;
    const Eigen::Vector3d latest_submap_pos = latest_affine.translation();

    const std::size_t logs_before_candidates = output.logs.size();
    std::vector<LoopCandidate> candidates;

    std::vector<Eigen::Vector3d> submap_positions;
    std::vector<double> submap_travel_distances;
    std::vector<Eigen::Affine3d> submap_affines;
    submap_positions.reserve(latest_idx + 1);
    submap_travel_distances.reserve(latest_idx + 1);
    submap_affines.reserve(latest_idx + 1);
    for (int i = 0; i <= latest_idx; i++) {
      submap_positions.emplace_back(submaps[i].pose.translation());
      submap_travel_distances.push_back(submaps[i].travel_distance);
      submap_affines.push_back(submaps[i].pose);
    }

    std::vector<std::pair<double, int>> distance_candidates =
      candidate_aggregator::collectDistanceCandidates(
      submap_positions, submap_travel_distances, latest_idx, search_config.aggregator);
    distance_candidates.erase(
      std::remove_if(
        distance_candidates.begin(), distance_candidates.end(),
        [&](const std::pair<double, int> & candidate) {return submaps[candidate.second].dropped;}),
      distance_candidates.end());

    if (config_.use_scan_context) {
      candidate_aggregator::collectScanContextCandidate(
        scan_context_db_,
        submap_travel_distances,
        latest_idx,
        search_config.aggregator,
        candidates,
        output.logs);
    }

    if (config_.use_bev_descriptor &&
      bev_descriptor_db_.size() > SubmapBEVDescriptor::DEFAULT_EXCLUDE_RECENT)
    {
      candidate_aggregator::rerankDistanceCandidatesWithBev(
        bev_descriptor_db_,
        submap_affines,
        latest_idx,
        search_config.aggregator,
        distance_candidates,
        candidates,
        output.logs);
    } else {
      candidate_aggregator::appendTopDistanceCandidates(
        distance_candidates, search_config.aggregator, candidates);
    }
    if (config_.use_solid_descriptor) {
      candidate_aggregator::collectSolidCandidates(
        solid_descriptor_db_,
        submap_affines,
        distance_candidates,
        latest_idx,
        search_config.aggregator,
        candidates,
        output.logs);
    }

    if (config_.use_triangle_descriptor) {
      candidate_aggregator::collectTriangleCandidate(
        triangle_db_,
        triangle_per_submap_,
        bev_descriptor_db_,
        config_.use_bev_descriptor,
        submap_travel_distances,
        latest_idx,
        search_config.aggregator,
        candidates,
        output.logs);
    }
    // The descriptor databases still hold submaps that left the map.
    candidates.erase(
      std::remove_if(
        candidates.begin(), candidates.end(),
        [&](const LoopCandidate & candidate) {
          return candidate.index >= 0 && candidate.index < latest_idx &&
                 submaps[candidate.index].dropped;
        }),
      candidates.end());
    if (
      search_config.scan_context_yaw_for_distance_candidates && config_.use_scan_context &&
      static_cast<int>(scan_context_db_.descriptors.size()) > latest_idx)
    {
      const auto & latest_descriptor = scan_context_db_.descriptors[latest_idx];
      for (auto & candidate : candidates) {
        if (
          candidate.source != LoopCandidate::Source::DISTANCE ||
          candidate.index >= static_cast<int>(scan_context_db_.descriptors.size()))
        {
          continue;
        }
        const auto alignment = ScanContext::distanceWithAlignment(
          latest_descriptor, scan_context_db_.descriptors[candidate.index]);
        // As for ScanContext candidates (candidate_aggregator): + shift sectors.
        double yaw = static_cast<double>(alignment.shift) * 2.0 * M_PI / ScanContext::NUM_SECTORS;
        while (yaw > M_PI) {
          yaw -= 2.0 * M_PI;
        }
        while (yaw < -M_PI) {
          yaw += 2.0 * M_PI;
        }
        candidate.descriptor_guess = true;
        candidate.yaw_rad = yaw;
        std::ostringstream oss;
        oss << "Distance candidate " << candidate.index << " takes ScanContext yaw_deg="
            << yaw * 180.0 / M_PI << " (sc_dist=" << alignment.distance << ")";
        output.logs.push_back(candidate_aggregator::LogLine{false, oss.str()});
      }
    }
    if (
      search_config.multi_floor_loop_gate && !candidates.empty() &&
      heightObservationLost(submaps, latest_idx))
    {
      output.logs.push_back(
        candidate_aggregator::LogLine{
          true, "Multi-floor gate: submap " + std::to_string(latest_idx) +
          " has no barometric height yet; its " + std::to_string(candidates.size()) +
          " loop candidate(s) are dropped"});
      candidates.clear();
    }
    if (search_config.multi_floor_loop_gate && !candidates.empty()) {
      const std::vector<Eigen::Vector3d> floor_positions =
        floorSegmentationPositions(submaps, latest_idx);
      const floor_segmentation::FloorSegmentation floors =
        floor_segmentation::segmentFloors(floor_positions, search_config.floor_segmentation);
      std::vector<LoopCandidate> same_floor;
      same_floor.reserve(candidates.size());
      for (const auto & candidate : candidates) {
        if (
          candidate.index < 0 || candidate.index >= latest_idx ||
          floor_segmentation::loopAllowed(
            floors, floor_positions, latest_idx, candidate.index,
            search_config.floor_segmentation))
        {
          same_floor.push_back(candidate);
          continue;
        }
        std::ostringstream oss;
        oss << "Multi-floor gate rejects loop candidate " << candidate.index << " ("
            << loop_verifier::sourceName(candidate.source) << ", floor "
            << floors.floor_ids[candidate.index] << ") for submap " << latest_idx
            << " (floor " << floors.floor_ids[latest_idx] << ", dz="
            << floor_positions[latest_idx].z() - floor_positions[candidate.index].z()
            << " m)";
        output.logs.push_back(candidate_aggregator::LogLine{true, oss.str()});
      }
      candidates.swap(same_floor);
    }
    if (search_config.low_overlap_loop_closure) {
      searchLowOverlapLoop(
        submaps, latest_idx, candidates, search_config, raw_cloud_provider, output);
      return output;
    }
    if (search_config.keyframe_icp_loop_closure) {
      searchKeyframeIcpLoop(
        submaps, latest_idx, candidates, search_config, raw_cloud_provider, output);
      return output;
    }
    loop_verifier::addStoredPoseStarts(candidates);
    if (search_config.coarse_alignment) {
      const auto nearest = std::find_if(
        candidates.begin(), candidates.end(), [](const LoopCandidate & candidate) {
          return candidate.source == LoopCandidate::Source::DISTANCE &&
                 !candidate.descriptor_guess;
        });
      if (nearest != candidates.end()) {
        LoopCandidate coarse = *nearest;
        coarse.coarse_start = true;
        candidates.push_back(coarse);
      }
    }
    if (candidates.empty()) {
      return output;
    }
    // The loop-search source (the latest submaps, aggregated and voxel-filtered) is
    // built only when there are candidates to register; it does not feed candidate
    // generation. An empty source returns with the logs as the old order gave them
    // (before candidate generation).
    // Aggregate latest N submaps as source (improves matching quality)
    pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_latest_submap_cloud_ptr(
      new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_latest_submap_cloud_sc_ptr(
      new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr latest_submap_cloud_local_ptr(
      new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr latest_submap_cloud_local_bbs_ptr(
      new pcl::PointCloud<pcl::PointXYZI>);
    for (int k = 0; k < search_config.search_submap_num && (latest_idx - k) >= 0; k++) {
      int src_idx = latest_idx - k;
      pcl::PointCloud<pcl::PointXYZI>::Ptr src_cloud = raw_cloud_provider(src_idx);
      if (src_cloud->empty()) {
        continue;
      }
      pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_src(new pcl::PointCloud<pcl::PointXYZI>);
      const Eigen::Affine3d & src_affine = submaps[src_idx].pose;
      pcl::transformPointCloud(*src_cloud, *transformed_src, src_affine.matrix().cast<float>());
      *transformed_latest_submap_cloud_ptr += *transformed_src;
      if (k < search_config.three_d_bbs_source_submap_num) {
        *transformed_latest_submap_cloud_sc_ptr += *transformed_src;
      }

      pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_src_local(
        new pcl::PointCloud<pcl::PointXYZI>);
      const Eigen::Matrix4f latest_frame_transform =
        (latest_affine.inverse() * src_affine).matrix().cast<float>();
      pcl::transformPointCloud(*src_cloud, *transformed_src_local, latest_frame_transform);
      *latest_submap_cloud_local_ptr += *transformed_src_local;
      if (k < search_config.three_d_bbs_source_submap_num) {
        *latest_submap_cloud_local_bbs_ptr += *transformed_src_local;
      }
    }
    if (
      transformed_latest_submap_cloud_ptr->empty() ||
      transformed_latest_submap_cloud_sc_ptr->empty() ||
      latest_submap_cloud_local_ptr->empty() ||
      latest_submap_cloud_local_bbs_ptr->empty())
    {
      output.logs.resize(logs_before_candidates);
      return output;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_source(new pcl::PointCloud<pcl::PointXYZI>);
    voxelgrid.setInputCloud(transformed_latest_submap_cloud_ptr);
    voxelgrid.filter(*filtered_source);
    if (filtered_source->empty()) {
      output.logs.resize(logs_before_candidates);
      return output;
    }
    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_source_sc(
      new pcl::PointCloud<pcl::PointXYZI>);
    voxelgrid.setInputCloud(transformed_latest_submap_cloud_sc_ptr);
    voxelgrid.filter(*filtered_source_sc);
    if (filtered_source_sc->empty()) {
      output.logs.resize(logs_before_candidates);
      return output;
    }
    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_source_local(
      new pcl::PointCloud<pcl::PointXYZI>);
    voxelgrid.setInputCloud(latest_submap_cloud_local_ptr);
    voxelgrid.filter(*filtered_source_local);
    if (filtered_source_local->empty()) {
      output.logs.resize(logs_before_candidates);
      return output;
    }
    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_source_local_bbs(
      new pcl::PointCloud<pcl::PointXYZI>);
    voxelgrid.setInputCloud(latest_submap_cloud_local_bbs_ptr);
    voxelgrid.filter(*filtered_source_local_bbs);
    if (filtered_source_local_bbs->empty()) {
      output.logs.resize(logs_before_candidates);
      return output;
    }

    const bool debug = search_config.aggregator.debug;
    char log_buffer[512];

    loop_verifier::SelectionState selection;
    bool attempted_registration = false;

    // The last candidate whose registration from the stored poses passed the gates.
    int stored_pose_valid_index = -1;
    for (const auto & candidate : candidates) {
      if (candidate.index < 0 || candidate.index >= latest_idx) {
        continue;
      }
      if (candidate.descriptor_guess && candidate.index == stored_pose_valid_index) {
        continue;
      }
      if (candidate.coarse_start && selection.best_valid.valid) {
        continue;
      }

      const Eigen::Affine3d & candidate_affine = submaps[candidate.index].pose;
      const bool scan_context_candidate =
        candidate.source == LoopCandidate::Source::SCAN_CONTEXT;
      const TargetCloudCacheVariant target_cache_variant =
        !scan_context_candidate ? TargetCloudCacheVariant::kRegular :
        (search_config.use_3d_bbs_for_scan_context ?
        TargetCloudCacheVariant::kScanContextWithThreeDBbs :
        TargetCloudCacheVariant::kScanContext);
      const int target_neighbor_radius =
        target_cache_variant == TargetCloudCacheVariant::kRegular ?
        search_config.search_submap_num : search_config.three_d_bbs_target_submap_radius;
      TargetCloudCacheKey target_cache_key;
      target_cache_key.candidate_index = candidate.index;
      target_cache_key.variant = target_cache_variant;
      target_cache_key.neighbor_radius = target_neighbor_radius;
      target_cache_key.bbs_neighbor_radius =
        search_config.three_d_bbs_target_submap_radius;
      target_cache_key.voxel_leaf_size = search_config.target_voxel_leaf_size;
      target_cache_key.bbs_voxel_leaf_size = search_config.three_d_bbs_voxel_leaf_size;
      for (int offset = -target_neighbor_radius;
        offset <= target_neighbor_radius; ++offset)
      {
        const int near_idx = candidate.index + offset;
        if (near_idx < 0 || near_idx >= num_submaps) {
          continue;
        }
        TargetCloudCacheRevision revision;
        revision.submap_index = near_idx;
        revision.content_revision = submaps[near_idx].content_revision;
        revision.pose = submaps[near_idx].pose.matrix();
        target_cache_key.revisions.push_back(revision);
      }

      TargetCloudCacheValue target_cache_value;
      const bool target_cache_hit = target_cloud_cache_.lookup(
        target_cache_key, &target_cache_value);
      if (!target_cache_hit) {
        // Build only the aggregate required by this candidate variant.  The
        // local aggregate is intentionally released after voxelization for
        // regular and non-BBS ScanContext candidates; retaining it would
        // recreate the RSS regression that motivated this cache.
        TargetCloudPtr aggregate(new TargetCloud);
        for (int offset = -target_neighbor_radius;
          offset <= target_neighbor_radius; ++offset)
        {
          const int near_idx = candidate.index + offset;
          if (near_idx < 0 || near_idx >= num_submaps) {
            continue;
          }
          pcl::PointCloud<pcl::PointXYZI>::Ptr submap_cloud_ptr = raw_cloud_provider(near_idx);
          if (submap_cloud_ptr->empty()) {
            continue;
          }
          pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_submap_cloud_ptr(
            new pcl::PointCloud<pcl::PointXYZI>);
          const Eigen::Affine3d & affine = submaps[near_idx].pose;
          pcl::transformPointCloud(
            *submap_cloud_ptr, *transformed_submap_cloud_ptr,
            affine.matrix().cast<float>());
          *aggregate += *transformed_submap_cloud_ptr;
        }
        if (aggregate->empty()) {
          continue;
        }

        TargetCloudPtr filtered(new TargetCloud);
        voxelgrid.setInputCloud(aggregate);
        voxelgrid.filter(*filtered);
        if (filtered->empty()) {
          continue;
        }
        if (target_cache_variant == TargetCloudCacheVariant::kRegular) {
          target_cache_value.filtered = filtered;
        } else {
          target_cache_value.filtered_bbs = filtered;
          if (target_cache_variant == TargetCloudCacheVariant::kScanContextWithThreeDBbs) {
            target_cache_value.bbs_aggregate = aggregate;
          }
        }
        // A zero content revision makes the key non-cacheable, so this
        // insertion is a no-op for legacy/unknown providers.  The generic
        // RegistrationPlugin contract is unaffected: setInputTarget below
        // still runs for every candidate, including cache hits.
        target_cloud_cache_.insert(target_cache_key, target_cache_value);
      }

      const TargetCloudPtr & submap_clouds_bbs_ptr = target_cache_value.bbs_aggregate;
      const TargetCloudPtr & filtered_clouds_ptr = target_cache_value.filtered;
      const TargetCloudPtr & filtered_clouds_sc_ptr = target_cache_value.filtered_bbs;

      pcl::PointCloud<pcl::PointXYZI>::Ptr output_cloud_ptr(
        new pcl::PointCloud<pcl::PointXYZI>);
      bool used_3d_bbs = false;
      double three_d_bbs_score_percentage = 0.0;
      double three_d_bbs_elapsed_msec = 0.0;
      Eigen::Matrix4f initial_guess =
        loop_verifier::computeInitialGuess(candidate_affine, latest_affine, candidate);
      const pcl::PointCloud<pcl::PointXYZI>::Ptr registration_source =
        candidate.source == LoopCandidate::Source::SCAN_CONTEXT ?
        filtered_source_sc : filtered_source;
      const pcl::PointCloud<pcl::PointXYZI>::Ptr registration_target =
        candidate.source == LoopCandidate::Source::SCAN_CONTEXT ?
        filtered_clouds_sc_ptr : filtered_clouds_ptr;
      if (candidate.source == LoopCandidate::Source::SCAN_CONTEXT &&
        search_config.use_3d_bbs_for_scan_context)
      {
        pcl::VoxelGrid<pcl::PointXYZI> three_d_bbs_voxelgrid;
        three_d_bbs_voxelgrid.setLeafSize(
          search_config.three_d_bbs_voxel_leaf_size,
          search_config.three_d_bbs_voxel_leaf_size,
          search_config.three_d_bbs_voxel_leaf_size);
        pcl::PointCloud<pcl::PointXYZI>::Ptr three_d_bbs_source(
          new pcl::PointCloud<pcl::PointXYZI>);
        pcl::PointCloud<pcl::PointXYZI>::Ptr three_d_bbs_target(
          new pcl::PointCloud<pcl::PointXYZI>);
        three_d_bbs_voxelgrid.setInputCloud(filtered_source_local_bbs);
        three_d_bbs_voxelgrid.filter(*three_d_bbs_source);
        three_d_bbs_voxelgrid.setInputCloud(submap_clouds_bbs_ptr);
        three_d_bbs_voxelgrid.filter(*three_d_bbs_target);

        ThreeDBBSLoopVerifierConfig bbs_config;
        bbs_config.min_level_res = search_config.three_d_bbs_min_level_res;
        bbs_config.max_level = search_config.three_d_bbs_max_level;
        bbs_config.score_threshold_percentage =
          search_config.three_d_bbs_score_threshold_percentage;
        bbs_config.timeout_msec = search_config.three_d_bbs_timeout_msec;
        bbs_config.num_threads = search_config.three_d_bbs_num_threads;
        bbs_config.translation_search_margin_m =
          search_config.three_d_bbs_translation_search_margin_m;
        bbs_config.roll_pitch_search_deg = search_config.three_d_bbs_roll_pitch_search_deg;
        bbs_config.yaw_search_deg = search_config.three_d_bbs_yaw_search_deg;
        const auto bbs_result = three_d_bbs_verifier.localize(
          three_d_bbs_source,
          three_d_bbs_target,
          Eigen::Isometry3d(latest_affine.matrix()),
          Eigen::Isometry3d(candidate_affine.matrix()),
          bbs_config);
        if (bbs_result.available) {
          three_d_bbs_score_percentage = bbs_result.score_percentage;
          three_d_bbs_elapsed_msec = bbs_result.elapsed_msec;
          used_3d_bbs = bbs_result.localized;
          if (bbs_result.localized) {
            initial_guess = bbs_result.correction_guess;
          }
          if (debug) {
            std::snprintf(
              log_buffer, sizeof(log_buffer),
              "3D-BBS %s for loop candidate %d -> %d "
              "(score=%.3f elapsed=%.2f ms timed_out=%s "
              "src=%zu tar=%zu)",
              bbs_result.localized ? "localized" : "missed",
              candidate.index,
              latest_idx,
              bbs_result.score_percentage,
              bbs_result.elapsed_msec,
              bbs_result.timed_out ? "true" : "false",
              three_d_bbs_source->size(),
              three_d_bbs_target->size());
            output.logs.push_back({true, std::string(log_buffer)});
          }
        }
      }
      if (candidate.coarse_start) {
        coarse_alignment::Config coarse_config;
        coarse_config.search_range_m =
          search_config.aggregator.range_of_searching_loop_closure;
        const coarse_alignment::Result coarse = coarse_alignment::align(
          *registration_source, latest_submap_pos, *registration_target,
          candidate_affine.translation(), coarse_config);
        if (debug) {
          std::snprintf(
            log_buffer, sizeof(log_buffer),
            "Coarse alignment of loop candidate %d -> %d: %s (score %.2f, elsewhere %.2f of it)",
            candidate.index, latest_idx, coarse.found ? "found" : "no clear answer", coarse.score,
            coarse.second_ratio);
          output.logs.push_back({true, std::string(log_buffer)});
        }
        if (!coarse.found) {
          continue;
        }
        initial_guess = coarse.correction;
      }
      attempted_registration = true;
      std::string target_error;
      // The cloud cache is deliberately below the plugin boundary.  Every
      // candidate still calls setInputTarget, because only a concrete plugin
      // may know whether its target cells/state can be safely reused; generic
      // RegistrationPlugin implementations must not inherit an NDT-specific
      // target_cells_ assumption.
      if (!registration.setInputTarget(registration_target, &target_error)) {
        if (debug) {
          std::snprintf(
            log_buffer, sizeof(log_buffer),
            "Rejected loop candidate %d -> %d because registration target setup failed: %s",
            candidate.index,
            latest_idx,
            target_error.c_str());
          output.logs.push_back({true, std::string(log_buffer)});
        }
        continue;
      }
      lidarslam::plugins::registration::AlignmentRequest alignment_request;
      alignment_request.source = registration_source;
      alignment_request.initial_guess_enabled =
        loop_verifier::shouldUseInitialGuess(candidate.source, used_3d_bbs) ||
        candidate.descriptor_guess || candidate.coarse_start;
      if (alignment_request.initial_guess_enabled) {
        alignment_request.initial_guess = initial_guess;
      }
      const auto alignment_result = registration.align(alignment_request);
      if (alignment_result.failure !=
        lidarslam::plugins::registration::FailureCode::kNone ||
        !alignment_result.converged || !alignment_result.aligned_source)
      {
        if (debug) {
          std::snprintf(
            log_buffer, sizeof(log_buffer),
            "Rejected loop candidate %d -> %d because registration did not converge "
            "(failure %d, converged %d: %s)",
            candidate.index,
            latest_idx, static_cast<int>(alignment_result.failure),
            alignment_result.converged ? 1 : 0, alignment_result.diagnostics.detail.c_str());
          output.logs.push_back({true, std::string(log_buffer)});
        }
        continue;
      }

      output_cloud_ptr = alignment_result.aligned_source;
      const double fitness_score = alignment_result.fitness_score;
      const Eigen::Matrix4f final_transformation = alignment_result.final_transformation;
      const double travel_distance =
        latest_moving_distance - submaps[candidate.index].travel_distance;
      const loop_verifier::RegistrationDelta registration_delta =
        loop_verifier::computeRegistrationDelta(
        final_transformation, latest_submap_pos, travel_distance);
      // Avoid building a target KD-tree for candidates that an earlier,
      // cheaper gate already rejects. Passing overlap=1 cannot trigger the
      // overlap gate and preserves the historical gate order.
      // A distance candidate registered from its descriptor yaw has the
      // descriptor caps.
      const LoopCandidate::Source gate_source = candidate.descriptor_guess ?
        LoopCandidate::Source::SCAN_CONTEXT : candidate.source;
      const loop_verifier::GateResult pre_overlap_gate = loop_verifier::evaluateGates(
        gate_source, fitness_score, registration_delta, search_config.gates, 1.0);
      RegistrationOverlapMetrics overlap_metrics;
      if (pre_overlap_gate.rejection == loop_verifier::GateRejection::NONE) {
        const pcl::PointCloud<pcl::PointXYZI>::Ptr overlap_target =
          candidate.source == LoopCandidate::Source::SCAN_CONTEXT ?
          filtered_clouds_sc_ptr : filtered_clouds_ptr;
        overlap_metrics = registrationOverlapMetrics(
          *output_cloud_ptr, *overlap_target, search_config.gates.overlap_max_distance_m,
          debug);
      }

      LoopCandidateResult candidate_result;
      candidate_result.index = candidate.index;
      candidate_result.selection_metric = candidate.selection_metric;
      candidate_result.fitness_score = fitness_score;
      candidate_result.travel_distance = travel_distance;
      const Eigen::Vector3d candidate_submap_pos = candidate_affine.translation();
      candidate_result.euclidean_distance = (latest_submap_pos - candidate_submap_pos).norm();
      candidate_result.translation_delta_m =
        loop_verifier::correctionTranslation(registration_delta, search_config.gates);
      candidate_result.rotation_delta_deg = registration_delta.rotation_deg;
      candidate_result.overlap_ratio = overlap_metrics.source_to_target;
      candidate_result.reverse_overlap_ratio = overlap_metrics.target_to_source;
      candidate_result.mutual_overlap_ratio = overlap_metrics.harmonic_mean;
      candidate_result.support_rmse_m = overlap_metrics.source_support_rmse_m;
      candidate_result.support_p90_m = overlap_metrics.source_support_p90_m;
      candidate_result.source = candidate.source;
      candidate_result.used_3d_bbs = used_3d_bbs;
      candidate_result.three_d_bbs_score_percentage = three_d_bbs_score_percentage;
      candidate_result.three_d_bbs_elapsed_msec = three_d_bbs_elapsed_msec;
      candidate_result.final_transformation = final_transformation;
      candidate_result.registration_covariance_valid =
        alignment_result.diagnostics.covariance_valid;
      candidate_result.registration_covariance = alignment_result.diagnostics.covariance;

      selection.considerConverged(candidate_result);

      const loop_verifier::GateResult gate = loop_verifier::evaluateGates(
        gate_source, fitness_score, registration_delta, search_config.gates,
        overlap_metrics.source_to_target);
      if (gate.rejection != loop_verifier::GateRejection::NONE) {
        if (debug) {
          switch (gate.rejection) {
            case loop_verifier::GateRejection::FITNESS:
              std::snprintf(
                log_buffer, sizeof(log_buffer),
                "Rejected loop candidate %d -> %d because fitness %.6f exceeds threshold %.6f",
                candidate.index,
                latest_idx,
                fitness_score,
                gate.score_threshold);
              output.logs.push_back({true, std::string(log_buffer)});
              break;
            case loop_verifier::GateRejection::TRANSLATION:
              std::snprintf(
                log_buffer, sizeof(log_buffer),
                "Rejected loop candidate %d -> %d because translation correction %.3f m "
                "exceeds %.3f m",
                candidate.index,
                latest_idx,
                candidate_result.translation_delta_m,
                gate.translation_cap_m);
              output.logs.push_back({true, std::string(log_buffer)});
              break;
            case loop_verifier::GateRejection::ROTATION:
              std::snprintf(
                log_buffer, sizeof(log_buffer),
                "Rejected loop candidate %d -> %d because rotation correction %.3f deg "
                "exceeds %.3f deg",
                candidate.index,
                latest_idx,
                registration_delta.rotation_deg,
                gate.rotation_cap_deg);
              output.logs.push_back({true, std::string(log_buffer)});
              break;
            case loop_verifier::GateRejection::DRIFT:
              std::snprintf(
                log_buffer, sizeof(log_buffer),
                "Rejected loop candidate %d -> %d because correction %.3f m at the query "
                "submap exceeds %.3f m for %.1f m of travel",
                candidate.index,
                latest_idx,
                registration_delta.query_displacement_m,
                gate.drift_cap_m,
                registration_delta.travel_distance_m);
              output.logs.push_back({true, std::string(log_buffer)});
              break;
            case loop_verifier::GateRejection::DRIFT_ROTATION:
              std::snprintf(
                log_buffer, sizeof(log_buffer),
                "Rejected loop candidate %d -> %d because rotation correction %.3f deg "
                "exceeds %.3f deg for %.1f m of travel",
                candidate.index,
                latest_idx,
                registration_delta.rotation_deg,
                gate.drift_rotation_cap_deg,
                registration_delta.travel_distance_m);
              output.logs.push_back({true, std::string(log_buffer)});
              break;
            case loop_verifier::GateRejection::OVERLAP:
              std::snprintf(
                log_buffer, sizeof(log_buffer),
                "Rejected loop candidate %d -> %d because overlap %.6f is below %.6f "
                "(max neighbor distance %.3f m)",
                candidate.index,
                latest_idx,
                overlap_metrics.source_to_target,
                gate.min_overlap_ratio,
                search_config.gates.overlap_max_distance_m);
              output.logs.push_back({true, std::string(log_buffer)});
              break;
            default:
              break;
          }
        }
        continue;
      }

      double information_ratio = 0.0;
      if (loop_verifier::rejectsAsDegenerate(
          search_config.gates, candidate_result.registration_covariance_valid,
          candidate_result.registration_covariance, &information_ratio))
      {
        if (debug) {
          std::snprintf(
            log_buffer, sizeof(log_buffer),
            "Rejected loop candidate %d -> %d because translational information ratio %.6f "
            "is below %.6f (degenerate registration)",
            candidate.index,
            latest_idx,
            information_ratio,
            search_config.gates.min_translation_information_ratio);
          output.logs.push_back({true, std::string(log_buffer)});
        }
        continue;
      }

      if (search_config.gates.min_upright_overlap > 0.0) {
        const Eigen::Vector3d aligned_pos =
          (final_transformation.cast<double>() * latest_submap_pos.homogeneous()).head<3>();
        const double upright_overlap = coarse_alignment::uprightOverlap(
          *output_cloud_ptr, aligned_pos, *registration_target);
        const double loop_distance =
          (aligned_pos - candidate_affine.translation()).head<2>().norm();
        const double required =
          loop_verifier::requiredUprightOverlap(search_config.gates, loop_distance);
        const bool rejected = upright_overlap < required;
        if (debug) {
          std::snprintf(
            log_buffer, sizeof(log_buffer),
            "%s loop candidate %d -> %d: upright overlap %.3f (at least %.3f) at %.1f m",
            rejected ? "Rejected" : "Kept", candidate.index, latest_idx, upright_overlap,
            required, loop_distance);
          output.logs.push_back({true, std::string(log_buffer)});
        }
        if (rejected) {
          continue;
        }
      }

      candidate_result.valid = true;
      selection.considerValid(candidate_result);
      if (candidate.source == LoopCandidate::Source::DISTANCE && !candidate.descriptor_guess) {
        stored_pose_valid_index = candidate.index;
      }
    }

    if (search_config.prefer_scan_context_candidates && selection.best_scan_context.valid) {
      if (
        !selection.best_valid.valid ||
        selection.best_valid.index != selection.best_scan_context.index ||
        selection.best_valid.source != LoopCandidate::Source::SCAN_CONTEXT)
      {
        std::ostringstream prefer_line;
        prefer_line << "Preferring valid ScanContext candidate id:" <<
          selection.best_scan_context.index << " over best candidate id:" <<
          (selection.best_valid.valid ?
        std::to_string(selection.best_valid.index) : std::string("none"));
        output.logs.push_back({false, prefer_line.str()});
      }
    }
    const LoopCandidateResult best_candidate =
      selection.select(search_config.prefer_scan_context_candidates);

    if (!best_candidate.valid) {
      const LoopCandidateResult & best_attempt = selection.best_attempt;
      if (best_attempt.index >= 0) {
        std::ostringstream attempt_line;
        attempt_line << "best_loop_candidate id:" << best_attempt.index
                     << " source:" << loop_verifier::sourceName(best_attempt.source)
                     << " latest_id:" << latest_idx
                     << " travel_distance:" << best_attempt.travel_distance
                     << " euclidean_distance:" << best_attempt.euclidean_distance
                     << " fitness:" << best_attempt.fitness_score
                     << " correction_translation:" << best_attempt.translation_delta_m
                     << " correction_rotation_deg:" << best_attempt.rotation_delta_deg
                     << " overlap_ratio:" << best_attempt.overlap_ratio
                     << " support_rmse_m:" << best_attempt.support_rmse_m
                     << " support_p90_m:" << best_attempt.support_p90_m;
        if (debug) {
          attempt_line << " reverse_overlap_ratio:" << best_attempt.reverse_overlap_ratio
                       << " mutual_overlap_ratio:" << best_attempt.mutual_overlap_ratio;
        }
        attempt_line
                     << " used_3d_bbs:" << best_attempt.used_3d_bbs
                     << " 3d_bbs_score:" << best_attempt.three_d_bbs_score_percentage;
        output.logs.push_back({false, attempt_line.str()});
      } else if (attempted_registration && debug) {
        std::snprintf(
          log_buffer, sizeof(log_buffer),
          "No converged loop candidate remained for latest submap %d",
          latest_idx);
        output.logs.push_back({true, std::string(log_buffer)});
      }
      return output;
    }

    output.proposal.found = true;
    output.proposal.pair_id = std::pair<int, int>(best_candidate.index, latest_idx);
    output.proposal.relative_pose = loop_verifier::composeLoopRelativePose(
      submaps[best_candidate.index].pose, latest_affine, best_candidate.final_transformation);
    output.proposal.fitness_score = best_candidate.fitness_score;
    output.proposal.source = best_candidate.source;
    loop_information::Matrix6d registration_hessian;
    if (best_candidate.registration_covariance_valid &&
      loop_information::invertPositiveDefinite(
        best_candidate.registration_covariance, &registration_hessian))
    {
      output.proposal.registration_information_valid = true;
      output.proposal.registration_information = loop_information::relativePoseInformation(
        Eigen::Isometry3d(latest_affine.matrix()), registration_hessian);
    }

    output.logs.push_back({false, "---"});
    std::ostringstream adjustment_line;
    adjustment_line << "PoseAdjustment distance:" << best_candidate.travel_distance
                    << ", score:" << best_candidate.fitness_score;
    output.logs.push_back({false, adjustment_line.str()});
    std::ostringstream id_line;
    id_line << "id_loop_point 1:" << best_candidate.index
            << " id_loop_point 2:" << latest_idx;
    output.logs.push_back({false, id_line.str()});
    std::ostringstream source_line;
    source_line << "loop_candidate_source:" << loop_verifier::sourceName(best_candidate.source);
    output.logs.push_back({false, source_line.str()});
    if (best_candidate.used_3d_bbs) {
      std::ostringstream bbs_line;
      bbs_line << "3d_bbs_score_percentage:" << best_candidate.three_d_bbs_score_percentage
               << " elapsed_msec:" << best_candidate.three_d_bbs_elapsed_msec;
      output.logs.push_back({false, bbs_line.str()});
    }
    std::ostringstream correction_line;
    correction_line << "correction translation[m]:" << best_candidate.translation_delta_m
                    << " rotation[deg]:" << best_candidate.rotation_delta_deg
                    << " overlap_ratio:" << best_candidate.overlap_ratio
                    << " support_rmse_m:" << best_candidate.support_rmse_m
                    << " support_p90_m:" << best_candidate.support_p90_m;
    if (debug) {
      correction_line << " reverse_overlap_ratio:" << best_candidate.reverse_overlap_ratio
                      << " mutual_overlap_ratio:" << best_candidate.mutual_overlap_ratio;
    }
    output.logs.push_back({false, correction_line.str()});
    output.logs.push_back({false, "final transformation:"});
    std::ostringstream transformation_line;
    transformation_line << best_candidate.final_transformation;
    output.logs.push_back({false, transformation_line.str()});

    return output;
  }

  // Relocalization after an odometry failure: submaps [segment_start, latest_idx] follow a break
  // (their stored poses may be off by metres and degrees), submaps before segment_start are the
  // map to find latest_idx in. A found proposal links the stored-pose-nearest earlier submap to
  // latest_idx like a loop edge, so the weakly linked segment moves into place.
  LoopSearchOutput relocalizeSubmap(
    const std::vector<SubmapMeta> & submaps,
    int latest_idx,
    int segment_start,
    const LoopSearchConfig & search_config,
    const LocalSubmapProvider & raw_cloud_provider,
    lidarslam::plugins::registration::RegistrationPlugin & registration,
    pcl::VoxelGrid<pcl::PointXYZI> & voxelgrid,
    ThreeDBBSLoopVerifier & three_d_bbs_verifier)
  {
    const RelocalizationConfig & cfg = search_config.relocalization;
    LoopSearchOutput output;
    const int num_submaps = static_cast<int>(submaps.size());
    if (segment_start <= 0 || latest_idx < segment_start || latest_idx >= num_submaps) {
      return output;
    }
    char log_buffer[512];
    const Eigen::Affine3d & latest_affine = submaps[latest_idx].pose;

    // Source in the world frame of the stored poses (as the loop search registers).
    CloudPtr source_world(new pcl::PointCloud<pcl::PointXYZI>);
    const int source_begin =
      std::max(segment_start, latest_idx - std::max(0, cfg.source_submap_num));
    for (int idx = source_begin; idx <= latest_idx; ++idx) {
      const CloudPtr cloud = raw_cloud_provider(idx);
      if (!cloud || cloud->empty()) {
        continue;
      }
      pcl::PointCloud<pcl::PointXYZI> transformed;
      pcl::transformPointCloud(*cloud, transformed, submaps[idx].pose.matrix().cast<float>());
      *source_world += transformed;
    }
    // Target: the nearest earlier submaps, in the world frame of the stored poses. With the
    // multi-floor gate, only those on the query's floor (as the loop search).
    floor_segmentation::FloorSegmentation floors;
    std::vector<Eigen::Vector3d> positions;
    if (search_config.multi_floor_loop_gate) {
      positions = floorSegmentationPositions(submaps, latest_idx);
      floors = floor_segmentation::segmentFloors(positions, search_config.floor_segmentation);
    }
    std::vector<std::pair<double, int>> nearby;
    int other_floor = 0;
    for (int idx = 0; idx < segment_start; ++idx) {
      const double distance =
        (submaps[idx].pose.translation() - latest_affine.translation()).norm();
      if (distance > cfg.target_radius_m) {
        continue;
      }
      if (
        search_config.multi_floor_loop_gate &&
        (heightObservationLost(submaps, latest_idx) ||
        !floor_segmentation::loopAllowed(
          floors, positions, latest_idx, idx, search_config.floor_segmentation)))
      {
        ++other_floor;
        continue;
      }
      nearby.emplace_back(distance, idx);
    }
    if (other_floor > 0) {
      std::snprintf(
        log_buffer, sizeof(log_buffer),
        "[relocalization] submap %d: multi-floor gate drops %d target submap(s) on another floor",
        latest_idx, other_floor);
      output.logs.push_back({true, std::string(log_buffer)});
    }
    std::sort(nearby.begin(), nearby.end());
    if (static_cast<int>(nearby.size()) > std::max(1, cfg.max_target_submaps)) {
      nearby.resize(static_cast<std::size_t>(std::max(1, cfg.max_target_submaps)));
    }
    CloudPtr target_world(new pcl::PointCloud<pcl::PointXYZI>);
    for (const auto & entry : nearby) {
      const CloudPtr cloud = raw_cloud_provider(entry.second);
      if (!cloud || cloud->empty()) {
        continue;
      }
      pcl::PointCloud<pcl::PointXYZI> transformed;
      pcl::transformPointCloud(
        *cloud, transformed, submaps[entry.second].pose.matrix().cast<float>());
      *target_world += transformed;
    }
    if (source_world->empty() || target_world->empty()) {
      std::snprintf(
        log_buffer, sizeof(log_buffer),
        "[relocalization] submap %d: no %s cloud (%zu earlier submaps within %.1f m)",
        latest_idx, source_world->empty() ? "source" : "target", nearby.size(),
        cfg.target_radius_m);
      output.logs.push_back({true, std::string(log_buffer)});
      return output;
    }

    // Global search: 3D-BBS over the full yaw range and the translation window.
    pcl::VoxelGrid<pcl::PointXYZI> bbs_voxelgrid;
    const float bbs_leaf = static_cast<float>(search_config.three_d_bbs_voxel_leaf_size);
    bbs_voxelgrid.setLeafSize(bbs_leaf, bbs_leaf, bbs_leaf);
    // 3D-BBS takes the source in its own frame and returns that frame's pose.
    CloudPtr source_local(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::transformPointCloud(
      *source_world, *source_local, latest_affine.inverse().matrix().cast<float>());
    CloudPtr bbs_source(new pcl::PointCloud<pcl::PointXYZI>);
    CloudPtr bbs_target(new pcl::PointCloud<pcl::PointXYZI>);
    bbs_voxelgrid.setInputCloud(source_local);
    bbs_voxelgrid.filter(*bbs_source);
    bbs_voxelgrid.setInputCloud(target_world);
    bbs_voxelgrid.filter(*bbs_target);
    ThreeDBBSLoopVerifierConfig bbs_config;
    bbs_config.min_level_res = search_config.three_d_bbs_min_level_res;
    bbs_config.max_level = search_config.three_d_bbs_max_level;
    bbs_config.score_threshold_percentage = cfg.score_threshold_percentage;
    bbs_config.timeout_msec = cfg.timeout_msec;
    bbs_config.num_threads = search_config.three_d_bbs_num_threads;
    bbs_config.translation_search_margin_m = cfg.search_margin_m;
    bbs_config.roll_pitch_search_deg = search_config.three_d_bbs_roll_pitch_search_deg;
    bbs_config.yaw_search_deg = 180.0;
    // Centre the rotation window on level ground: the stored heading is what may be wrong.
    Eigen::Isometry3d search_center = Eigen::Isometry3d::Identity();
    search_center.translation() = latest_affine.translation();
    const ThreeDBBSLoopVerification bbs = three_d_bbs_verifier.localize(
      bbs_source, bbs_target, Eigen::Isometry3d(latest_affine.matrix()), search_center,
      bbs_config);
    if (!bbs.available || !bbs.localized) {
      std::snprintf(
        log_buffer, sizeof(log_buffer),
        "[relocalization] submap %d: 3D-BBS %s (score %.3f, %zu source / %zu target points, "
        "%zu earlier submaps)",
        latest_idx, bbs.available ? "found no pose" : "is not built in", bbs.score_percentage,
        bbs_source->size(), bbs_target->size(), nearby.size());
      output.logs.push_back({true, std::string(log_buffer)});
      return output;
    }

    // Refinement with the loop registration from the 3D-BBS correction.
    CloudPtr filtered_source(new pcl::PointCloud<pcl::PointXYZI>);
    CloudPtr filtered_target(new pcl::PointCloud<pcl::PointXYZI>);
    voxelgrid.setInputCloud(source_world);
    voxelgrid.filter(*filtered_source);
    voxelgrid.setInputCloud(target_world);
    voxelgrid.filter(*filtered_target);
    std::string target_error;
    if (!registration.setInputTarget(filtered_target, &target_error)) {
      output.logs.push_back(
        {true, "[relocalization] registration target setup failed: " + target_error});
      return output;
    }
    lidarslam::plugins::registration::AlignmentRequest request;
    request.source = filtered_source;
    request.initial_guess_enabled = true;
    request.initial_guess = bbs.correction_guess;
    const auto alignment = registration.align(request);
    if (alignment.failure != lidarslam::plugins::registration::FailureCode::kNone ||
      !alignment.converged || !alignment.aligned_source)
    {
      std::snprintf(
        log_buffer, sizeof(log_buffer),
        "[relocalization] submap %d: refinement did not converge (3D-BBS score %.3f)",
        latest_idx, bbs.score_percentage);
      output.logs.push_back({true, std::string(log_buffer)});
      return output;
    }
    const Eigen::Affine3d bbs_pose(bbs.correction_guess.cast<double>() * latest_affine.matrix());
    const Eigen::Affine3d refined_pose(
      alignment.final_transformation.cast<double>() * latest_affine.matrix());
    const double refinement_shift = (refined_pose.translation() - bbs_pose.translation()).norm();
    const RegistrationOverlapMetrics overlap = registrationOverlapMetrics(
      *alignment.aligned_source, *filtered_target, search_config.gates.overlap_max_distance_m,
      false);
    const double fitness_threshold = search_config.gates.generic_score_threshold;
    const bool fitness_ok = !(fitness_threshold > 0.0) ||
      alignment.fitness_score < fitness_threshold;
    if (!fitness_ok || overlap.source_to_target < cfg.min_overlap_ratio ||
      refinement_shift > cfg.max_refinement_shift_m)
    {
      std::snprintf(
        log_buffer, sizeof(log_buffer),
        "[relocalization] submap %d: rejected (3D-BBS score %.3f, fitness %.4f / %.4f, overlap "
        "%.3f / %.3f, refinement shift %.2f / %.2f m)",
        latest_idx, bbs.score_percentage, alignment.fitness_score, fitness_threshold,
        overlap.source_to_target, cfg.min_overlap_ratio, refinement_shift,
        cfg.max_refinement_shift_m);
      output.logs.push_back({true, std::string(log_buffer)});
      return output;
    }

    // The earlier submap nearest the relocalized pose anchors the edge.
    int anchor = nearby.front().second;
    double anchor_distance = std::numeric_limits<double>::max();
    for (const auto & entry : nearby) {
      const double distance =
        (submaps[entry.second].pose.translation() - refined_pose.translation()).norm();
      if (distance < anchor_distance) {
        anchor_distance = distance;
        anchor = entry.second;
      }
    }
    output.proposal.found = true;
    output.proposal.pair_id = std::make_pair(anchor, latest_idx);
    output.proposal.relative_pose = loop_verifier::composeLoopRelativePose(
      submaps[anchor].pose, latest_affine, alignment.final_transformation);
    output.proposal.fitness_score = alignment.fitness_score;
    loop_information::Matrix6d registration_hessian;
    if (alignment.diagnostics.covariance_valid &&
      loop_information::invertPositiveDefinite(
        alignment.diagnostics.covariance, &registration_hessian))
    {
      output.proposal.registration_information_valid = true;
      output.proposal.registration_information = loop_information::relativePoseInformation(
        Eigen::Isometry3d(latest_affine.matrix()), registration_hessian);
    }
    const Eigen::Affine3d correction = refined_pose * latest_affine.inverse();
    std::snprintf(
      log_buffer, sizeof(log_buffer),
      "[relocalization] submap %d re-anchored on submap %d: correction %.2f m / %.1f deg "
      "(3D-BBS score %.3f in %.0f ms, fitness %.4f, overlap %.3f)",
      latest_idx, anchor, correction.translation().norm(),
      Eigen::AngleAxisd(correction.rotation()).angle() * 180.0 / M_PI, bbs.score_percentage,
      bbs.elapsed_msec, alignment.fitness_score, overlap.source_to_target);
    output.logs.push_back({true, std::string(log_buffer)});
    return output;
  }

  const DescriptorConfig & config() const {return config_;}

  ScanContext::Database & scanContextDb() {return scan_context_db_;}
  SubmapBEVDescriptor::Database & bevDescriptorDb() {return bev_descriptor_db_;}
  SolidDescriptor::Database & solidDescriptorDb() {return solid_descriptor_db_;}
  triangle::TriangleDatabase & triangleDb() {return triangle_db_;}
  const std::vector<candidate_aggregator::TriangleSubmapFeatures> & trianglePerSubmap() const
  {
    return triangle_per_submap_;
  }

  const TargetCloudCache & targetCloudCache() const {return target_cloud_cache_;}

private:
  DescriptorConfig config_;
  ScanContext::Database scan_context_db_;
  SubmapBEVDescriptor::Database bev_descriptor_db_;
  SolidDescriptor::Database solid_descriptor_db_;
  triangle::TriangleDatabase triangle_db_;
  std::vector<candidate_aggregator::TriangleSubmapFeatures> triangle_per_submap_;
  int triangle_next_submap_idx_{0};
  TargetCloudCache target_cloud_cache_;
};

}  // namespace backend_core
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__BACKEND_CORE_HPP_
