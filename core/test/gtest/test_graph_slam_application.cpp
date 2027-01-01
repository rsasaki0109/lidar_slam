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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "graph_based_slam/graph_slam_application.hpp"
#include "graph_based_slam/loop_search_poses.hpp"
#include "graph_based_slam/registration_factory.hpp"

namespace graphslam
{
namespace
{

using Cloud = pcl::PointCloud<pcl::PointXYZI>;

struct Fixture
{
  std::unique_ptr<GraphSlamApplication> makeApplication(int stride = 1)
  {
    GraphSlamApplicationConfig config;
    config.registration_method = "GICP";
    config.loop_search_query_stride = stride;
    return std::unique_ptr<GraphSlamApplication>(new GraphSlamApplication(config));
  }
};

backend_core::BackendCore::CloudPtr emptyCloud(int index)
{
  static_cast<void>(index);
  backend_core::BackendCore::CloudPtr cloud(new Cloud);
  return cloud;
}

std::vector<backend_core::SubmapMeta> submaps(int count)
{
  std::vector<backend_core::SubmapMeta> result(static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i) {
    result[static_cast<std::size_t>(i)].pose.translation().x() = i * 10.0;
    result[static_cast<std::size_t>(i)].travel_distance = i * 10.0;
  }
  return result;
}

TEST(GraphSlamApplication, BatchAndIncrementalInputProduceTheSameQueryOrder)
{
  Fixture batch_fixture;
  auto batch = batch_fixture.makeApplication();
  const auto batch_events = batch->processSubmaps(submaps(5), emptyCloud);

  Fixture incremental_fixture;
  auto incremental = incremental_fixture.makeApplication();
  std::vector<LoopSearchEvent> incremental_events;
  for (int count = 1; count <= 5; ++count) {
    const auto events = incremental->processSubmaps(submaps(count), emptyCloud);
    incremental_events.insert(incremental_events.end(), events.begin(), events.end());
  }

  ASSERT_EQ(batch_events.size(), 4U);
  ASSERT_EQ(incremental_events.size(), batch_events.size());
  for (std::size_t i = 0; i < batch_events.size(); ++i) {
    EXPECT_EQ(batch_events[i].query_index, incremental_events[i].query_index);
    EXPECT_EQ(batch_events[i].registration_searched, incremental_events[i].registration_searched);
    EXPECT_EQ(batch_events[i].graph_changed, incremental_events[i].graph_changed);
    EXPECT_EQ(batch_events[i].loop_edges.size(), incremental_events[i].loop_edges.size());
  }
  EXPECT_EQ(batch->stateSnapshot().next_query_index, 5);
  EXPECT_EQ(incremental->stateSnapshot().next_query_index, 5);
}

TEST(GraphSlamApplication, StrideSkipsRegistrationButStillAdvancesEveryQuery)
{
  Fixture fixture;
  auto application = fixture.makeApplication(2);
  const auto events = application->processSubmaps(submaps(6), emptyCloud);

  ASSERT_EQ(events.size(), 5U);
  EXPECT_TRUE(events[0].registration_searched);
  EXPECT_FALSE(events[1].registration_searched);
  EXPECT_TRUE(events[2].registration_searched);
  EXPECT_FALSE(events[3].registration_searched);
  EXPECT_TRUE(events[4].registration_searched);
  EXPECT_EQ(application->stateSnapshot().next_query_index, 6);
}

TEST(GraphSlamApplication, BacklogStrideSkipsRegistrationOnlyWhileSubmapsWait)
{
  GraphSlamApplicationConfig config;
  config.registration_method = "GICP";
  config.loop_search_backlog_stride = 3;
  GraphSlamApplication application(config);
  const auto behind = application.processSubmaps(submaps(7), emptyCloud, 100);
  ASSERT_EQ(behind.size(), 6U);
  for (const auto & event : behind) {
    EXPECT_EQ(event.registration_searched, event.query_index == 2 || event.query_index == 5);
  }
  const auto caught_up = application.processSubmaps(submaps(10), emptyCloud);
  ASSERT_EQ(caught_up.size(), 3U);
  for (const auto & event : caught_up) {
    EXPECT_TRUE(event.registration_searched);
  }
}

TEST(GraphSlamApplication, OwnsDeterministicDescriptorAggregationAndFiltering)
{
  GraphSlamApplicationConfig config;
  config.registration_method = "GICP";
  config.descriptors.use_scan_context = true;
  config.loop_search.search_submap_num = 3;
  config.loop_search_query_stride = 100;
  GraphSlamApplication application(config);
  std::vector<int> requested_indices;
  const auto provider = [&requested_indices](int index) {
      requested_indices.push_back(index);
      backend_core::BackendCore::CloudPtr cloud(new Cloud);
      pcl::PointXYZI point;
      point.x = static_cast<float>(index);
      cloud->push_back(point);
      return cloud;
    };

  const auto events = application.processSubmaps(submaps(3), provider);

  ASSERT_EQ(events.size(), 2U);
  const std::vector<int> expected {0, 1, 0, 2, 1, 0};
  EXPECT_EQ(requested_indices, expected);
}

TEST(GraphSlamApplication, MultiFloorLoopGateRejectsCandidatesOnAnotherFloor)
{
  // Ground floor along +x, a stair flight up 3 m, the upper floor back along -x: the last
  // submap is 3 m straight above the first, a distance candidate that must not be registered.
  const std::vector<Eigen::Vector3d> positions {
    {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {20.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, {40.0, 0.0, 0.0},
    {40.0, 8.0, 3.0}, {30.0, 8.0, 3.0}, {20.0, 8.0, 3.0}, {10.0, 8.0, 3.0}, {0.0, 8.0, 3.0},
    {0.0, 0.0, 3.0}};
  std::vector<backend_core::SubmapMeta> metas(positions.size());
  double travel = 0.0;
  for (std::size_t i = 0; i < positions.size(); ++i) {
    if (i > 0) {
      travel += (positions[i] - positions[i - 1]).norm();
    }
    metas[i].pose.translation() = positions[i];
    metas[i].travel_distance = travel;
  }

  GraphSlamApplicationConfig config;
  config.registration_method = "GICP";
  config.loop_search.aggregator.distance_loop_closure = 20.0;
  config.loop_search.aggregator.range_of_searching_loop_closure = 10.0;
  config.loop_search.aggregator.max_loop_candidate_count = 3;
  config.loop_search.multi_floor_loop_gate = true;
  GraphSlamApplication application(config);
  int requested_ground_floor_clouds = 0;
  const auto provider = [&requested_ground_floor_clouds, &positions](int index) {
      if (positions[static_cast<std::size_t>(index)].z() < 1.0) {
        ++requested_ground_floor_clouds;
      }
      backend_core::BackendCore::CloudPtr cloud(new Cloud);
      pcl::PointXYZI point;
      point.x = static_cast<float>(index);
      cloud->push_back(point);
      return cloud;
    };

  const auto events = application.processSubmaps(metas, provider);

  ASSERT_EQ(events.size(), positions.size() - 1);
  int rejections = 0;
  bool last_rejects_first = false;
  for (const auto & event : events) {
    EXPECT_TRUE(event.loop_edges.empty());
    for (const auto & line : event.search_output.logs) {
      if (line.text.find("Multi-floor gate rejects") != std::string::npos) {
        ++rejections;
        if (event.query_index == 10 && line.text.find("candidate 0 ") != std::string::npos) {
          last_rejects_first = true;
        }
      }
    }
  }
  EXPECT_GE(rejections, 3);
  EXPECT_TRUE(last_rejects_first);
  // Every candidate was refused before registration, so no target cloud was assembled.
  EXPECT_EQ(requested_ground_floor_clouds, 0);
}

TEST(GraphSlamApplication, MultiFloorLoopGateUsesHeightObservations)
{
  // The odometry misses the 3 m ride (every pose at z = 0); the barometer heights show it.
  const std::vector<Eigen::Vector3d> positions {
    {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {20.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, {40.0, 0.0, 0.0},
    {40.0, 0.0, 3.0}, {30.0, 0.0, 3.0}, {20.0, 0.0, 3.0}, {10.0, 0.0, 3.0}, {0.0, 0.0, 3.0}};
  std::vector<backend_core::SubmapMeta> metas(positions.size());
  double travel = 0.0;
  for (std::size_t i = 0; i < positions.size(); ++i) {
    if (i > 0) {
      travel += (positions[i] - positions[i - 1]).head<2>().norm() + 1.0;
    }
    metas[i].pose.translation() = Eigen::Vector3d(positions[i].x(), positions[i].y(), 0.0);
    metas[i].travel_distance = travel;
    metas[i].has_height_observation = true;
    metas[i].height_observation_m = 100.0 + positions[i].z();  // any datum
  }
  const auto floor_positions = backend_core::floorSegmentationPositions(metas, 9);
  ASSERT_EQ(floor_positions.size(), 10U);
  EXPECT_DOUBLE_EQ(floor_positions[9].z(), 3.0);
  // One submap without an observation: the pose heights are used for all.
  auto partial = metas;
  partial[3].has_height_observation = false;
  EXPECT_DOUBLE_EQ(backend_core::floorSegmentationPositions(partial, 9)[9].z(), 0.0);

  GraphSlamApplicationConfig config;
  config.registration_method = "GICP";
  config.loop_search.aggregator.distance_loop_closure = 20.0;
  config.loop_search.aggregator.range_of_searching_loop_closure = 5.0;
  config.loop_search.aggregator.max_loop_candidate_count = 3;
  config.loop_search.multi_floor_loop_gate = true;
  GraphSlamApplication application(config);
  int requested_clouds = 0;
  const auto provider = [&requested_clouds](int index) {
      ++requested_clouds;
      backend_core::BackendCore::CloudPtr cloud(new Cloud);
      pcl::PointXYZI point;
      point.x = static_cast<float>(index);
      cloud->push_back(point);
      return cloud;
    };
  int rejections = 0;
  for (const auto & event : application.processSubmaps(metas, provider)) {
    for (const auto & line : event.search_output.logs) {
      if (line.text.find("Multi-floor gate rejects") != std::string::npos) {
        ++rejections;
      }
    }
  }
  // Submaps 5..9 lie (in the stored poses) on top of 4..0: every candidate is refused.
  EXPECT_GE(rejections, 4);
  EXPECT_EQ(requested_clouds, 0);

  // The barometer stalls before the newest submaps: their floor is unknown, not the pose height's.
  auto stalled = metas;
  stalled[8].has_height_observation = false;
  stalled[9].has_height_observation = false;
  GraphSlamApplication stalled_application(config);
  int dropped = 0;
  for (const auto & event : stalled_application.processSubmaps(stalled, provider)) {
    for (const auto & line : event.search_output.logs) {
      if (line.text.find("has no barometric height yet") != std::string::npos) {
        ++dropped;
      }
    }
  }
  EXPECT_EQ(dropped, 2);
  EXPECT_EQ(requested_clouds, 0);
}

TEST(GraphSlamApplication, MultiFloorLoopGateLimitsRelocalizationTargetsToTheQueryFloor)
{
  // Ground floor, a stair flight, the upper floor; the odometry fails before submap 6, the
  // first submap that completes the upper floor's plateau.
  const std::vector<Eigen::Vector3d> positions {
    {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {20.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, {40.0, 0.0, 0.0},
    {40.0, 8.0, 3.0}, {30.0, 8.0, 3.0}, {20.0, 8.0, 3.0}};
  std::vector<backend_core::SubmapMeta> metas(positions.size());
  double travel = 0.0;
  for (std::size_t i = 0; i < positions.size(); ++i) {
    if (i > 0) {
      travel += (positions[i] - positions[i - 1]).norm();
    }
    metas[i].pose.translation() = positions[i];
    metas[i].travel_distance = travel;
  }
  metas[6].odometry_break_before = true;
  const auto provider = [](int index) {
      backend_core::BackendCore::CloudPtr cloud(new Cloud);
      pcl::PointXYZI point;
      point.x = static_cast<float>(index);
      cloud->push_back(point);
      return cloud;
    };
  const auto relocalization_lines = [&](bool gate) {
      GraphSlamApplicationConfig config;
      config.registration_method = "GICP";
      config.loop_search.relocalization.enable = true;
      config.loop_search.relocalization.max_attempts = 1;
      config.loop_search.multi_floor_loop_gate = gate;
      GraphSlamApplication application(config);
      std::vector<std::string> lines;
      for (const auto & event : application.processSubmaps(metas, provider)) {
        for (const auto & line : event.search_output.logs) {
          if (line.text.find("[relocalization]") != std::string::npos) {
            lines.push_back(line.text);
          }
        }
      }
      return lines;
    };

  const std::vector<std::string> gated = relocalization_lines(true);
  bool dropped = false;
  for (const auto & line : gated) {
    dropped = dropped ||
      line.find("submap 6: multi-floor gate drops 5 target submap(s)") != std::string::npos;
  }
  EXPECT_TRUE(dropped);
  for (const auto & line : relocalization_lines(false)) {
    EXPECT_EQ(line.find("multi-floor gate"), std::string::npos) << line;
  }
}

TEST(GraphSlamApplication, OwnsTheCanonicalDeduplicatedLoopEdgeSet)
{
  Fixture fixture;
  auto application = fixture.makeApplication();
  GraphSlamApplication::LoopEdge edge;
  edge.pair_id = {9, 2};
  edge.relative_pose.translation().x() = 7.0;
  edge.fitness_score = 0.3;

  ASSERT_TRUE(application->upsertLoopEdge(edge));
  const auto edges = application->stateSnapshot().loop_edges;
  ASSERT_EQ(edges.size(), 1U);
  EXPECT_EQ(edges[0].pair_id, std::make_pair(2, 9));
  EXPECT_DOUBLE_EQ(edges[0].relative_pose.translation().x(), -7.0);
  EXPECT_DOUBLE_EQ(edges[0].fitness_score, 0.3);
}

TEST(GraphSlamApplication, AddedEdgesStandBesideTheNearbyOnes)
{
  Fixture fixture;
  auto application = fixture.makeApplication();
  GraphSlamApplication::LoopEdge edge;
  edge.pair_id = {2, 9};
  edge.fitness_score = 0.1;
  ASSERT_TRUE(application->upsertLoopEdge(edge));
  edge.pair_id = {3, 10};
  edge.fitness_score = 0.3;
  application->addLoopEdge(edge, false);
  edge.relative_pose.translation().x() = 1.0;
  application->addLoopEdge(edge, true);

  const auto edges = application->stateSnapshot().loop_edges;
  ASSERT_EQ(edges.size(), 2U);
  EXPECT_EQ(edges[0].pair_id, std::make_pair(2, 9));
  EXPECT_FALSE(edges[0].trusted);
  EXPECT_EQ(edges[1].pair_id, std::make_pair(3, 10));
  EXPECT_TRUE(edges[1].trusted);
  EXPECT_DOUBLE_EQ(edges[1].relative_pose.translation().x(), 1.0);
}

TEST(GraphSlamApplication, OptimizesPlainPoseGraphRequestsThroughTheSharedEntryPoint)
{
  Fixture fixture;
  auto application = fixture.makeApplication();
  GraphSlamApplication::LoopEdge future_edge;
  future_edge.pair_id = {0, 5};
  future_edge.fitness_score = 0.1;
  ASSERT_TRUE(application->upsertLoopEdge(future_edge));
  PoseGraphRequest request;
  request.submaps.resize(1);
  request.submaps[0].pose.translation().x() = 3.5;

  const auto result = application->optimize(request);

  ASSERT_EQ(result.poses.size(), 1U);
  EXPECT_DOUBLE_EQ(result.poses[0].translation().x(), 3.5);
}

TEST(GraphSlamApplication, OnlineAndOfflineBatchingProduceByteIdenticalArtifacts)
{
  Fixture fixture;
  auto online = fixture.makeApplication();
  auto offline = fixture.makeApplication();
  const auto ordered_submaps = submaps(4);

  // A live callback may receive the complete prefix, while bag replay can
  // submit one ordered submap at a time. Both paths enter the same engine.
  online->processSubmaps(ordered_submaps, emptyCloud);
  for (int count = 1; count <= 4; ++count) {
    offline->processSubmaps(submaps(count), emptyCloud);
  }

  GraphSlamApplication::LoopEdge edge;
  edge.pair_id = {0, 3};
  edge.relative_pose.translation().x() = 30.0;
  edge.fitness_score = 0.125;
  ASSERT_TRUE(online->upsertLoopEdge(edge));
  ASSERT_TRUE(offline->upsertLoopEdge(edge));

  PoseGraphRequest pose_graph_request;
  pose_graph_request.submaps.resize(ordered_submaps.size());
  for (std::size_t i = 0; i < ordered_submaps.size(); ++i) {
    pose_graph_request.submaps[i].pose =
      Eigen::Isometry3d(ordered_submaps[i].pose.matrix());
  }
  const std::vector<double> timestamps {1000.0, 1001.0, 1002.0, 1003.0};
  const auto online_result = online->optimizeAndSerialize(
    pose_graph_request, timestamps);
  const auto offline_result = offline->optimizeAndSerialize(
    pose_graph_request, timestamps);

  EXPECT_EQ(
    online_result.artifacts.loop_edges_csv,
    offline_result.artifacts.loop_edges_csv);
  EXPECT_EQ(
    online_result.artifacts.trajectory_optimized_tum,
    offline_result.artifacts.trajectory_optimized_tum);
  EXPECT_EQ(
    online_result.optimization.pose_graph_g2o,
    offline_result.optimization.pose_graph_g2o);
  EXPECT_EQ(online_result.artifacts.loop_edge_count, 1U);
  EXPECT_FALSE(online_result.artifacts.trajectory_optimized_tum.empty());
}

TEST(GraphSlamApplication, ArtifactRequestRejectsMismatchedTimestamps)
{
  Fixture fixture;
  auto application = fixture.makeApplication();
  ArtifactRequest request;
  request.timestamps.push_back(1.0);
  EXPECT_THROW(
    static_cast<void>(application->deterministicArtifacts(request)),
    std::invalid_argument);
}

TEST(GraphSlamApplication, RejectsInvalidWorkflowConfiguration)
{
  GraphSlamApplicationConfig config;
  config.registration_method = "GICP";
  config.loop_search_query_stride = 0;
  EXPECT_THROW(static_cast<void>(GraphSlamApplication(config)), std::invalid_argument);
}

TEST(GraphSlamApplication, RejectsInvalidOwnedEngineConfiguration)
{
  GraphSlamApplicationConfig config;
  config.registration_method = "not-a-registration";
  EXPECT_THROW(static_cast<void>(GraphSlamApplication(config)), std::invalid_argument);

  config.registration_method = "GICP";
  config.voxel_leaf_size = 0.0;
  EXPECT_THROW(static_cast<void>(GraphSlamApplication(config)), std::invalid_argument);

  config.voxel_leaf_size = 0.2;
  config.ndt_step_size = 0.0;
  EXPECT_THROW(static_cast<void>(GraphSlamApplication(config)), std::invalid_argument);
}

// A corner of three planes (floor and two walls), so that every degree of freedom is constrained.
Cloud::Ptr cornerCloud()
{
  Cloud::Ptr cloud(new Cloud);
  for (int a = 0; a < 40; ++a) {
    for (int b = 0; b < 40; ++b) {
      const float u = 0.1F * static_cast<float>(a) + 0.01F * static_cast<float>(b % 3);
      const float v = 0.1F * static_cast<float>(b) + 0.01F * static_cast<float>(a % 3);
      pcl::PointXYZI point;
      point.intensity = 0.0F;
      point.x = u; point.y = v; point.z = 0.0F;
      cloud->push_back(point);
      point.x = u; point.y = 0.0F; point.z = v;
      cloud->push_back(point);
      point.x = 0.0F; point.y = u; point.z = v;
      cloud->push_back(point);
    }
  }
  return cloud;
}

TEST(GraphSlamApplication, SmallGicpLoopRegistrationRecoversAShift)
{
  // small_gicp is vendored (third_party/small_gicp), so SMALL_GICP is in every build.
  const auto registration = backend_core::makeLoopRegistration("SMALL_GICP", 2.0, 1, 0.5, 1e-5);
  ASSERT_TRUE(registration);
  const Cloud::Ptr target = cornerCloud();
  Eigen::Matrix4f shift = Eigen::Matrix4f::Identity();
  shift.block<3, 1>(0, 3) = Eigen::Vector3f(0.05F, -0.03F, 0.02F);
  Cloud::Ptr source(new Cloud);
  pcl::transformPointCloud(*target, *source, shift);
  registration->setInputTarget(target);
  registration->setInputSource(source);
  Cloud aligned;
  registration->align(aligned, Eigen::Matrix4f::Identity());
  ASSERT_TRUE(registration->hasConverged());
  const Eigen::Matrix4f error = registration->getFinalTransformation() * shift;
  const float translation_error = error.block<3, 1>(0, 3).norm();
  const float rotation_error = (error.block<3, 3>(0, 0) - Eigen::Matrix3f::Identity()).norm();
  EXPECT_LT(translation_error, 1e-3F);
  EXPECT_LT(rotation_error, 1e-4F);

  GraphSlamApplicationConfig config;
  config.registration_method = "SMALL_GICP";
  EXPECT_NO_THROW(static_cast<void>(GraphSlamApplication(config)));
}

// A room of 12 x 8 x 3 m with two pillars, no two walls alike.
Cloud::Ptr roomCloud()
{
  Cloud::Ptr cloud(new Cloud);
  const auto wall = [&](
    const Eigen::Vector3f & origin, const Eigen::Vector3f & u, const Eigen::Vector3f & v) {
      const int rows = static_cast<int>(u.norm() / 0.15F);
      const int columns = static_cast<int>(v.norm() / 0.15F);
      for (int a = 0; a <= rows; ++a) {
        for (int b = 0; b <= columns; ++b) {
          const Eigen::Vector3f p = origin + u * (static_cast<float>(a) / rows) +
            v * (static_cast<float>(b) / columns);
          pcl::PointXYZI point;
          point.x = p.x(); point.y = p.y(); point.z = p.z(); point.intensity = 0.0F;
          cloud->push_back(point);
        }
      }
    };
  const Eigen::Vector3f up(0.0F, 0.0F, 3.0F);
  const auto box = [&](float x, float y, float dx, float dy) {
      wall({x, y, 0.0F}, {dx, 0.0F, 0.0F}, up);
      wall({x, y + dy, 0.0F}, {dx, 0.0F, 0.0F}, up);
      wall({x, y, 0.0F}, {0.0F, dy, 0.0F}, up);
      wall({x + dx, y, 0.0F}, {0.0F, dy, 0.0F}, up);
    };
  wall({0.0F, 0.0F, 0.0F}, {12.0F, 0.0F, 0.0F}, {0.0F, 8.0F, 0.0F});
  box(0.0F, 0.0F, 12.0F, 8.0F);
  box(3.0F, 2.0F, 1.0F, 1.5F);
  box(8.0F, 5.0F, 2.0F, 0.8F);
  return cloud;
}

float translationError(const Eigen::Matrix4f & estimate, const Eigen::Matrix4f & truth)
{
  // At the room's centre, so that the rotation error counts too.
  const Eigen::Vector4f center(6.0F, 4.0F, 1.5F, 1.0F);
  return ((estimate - truth) * center).head<3>().norm();
}

TEST(GraphSlamApplication, NdtSmallGicpIsAccurateFromAPoorGuess)
{
  const Cloud::Ptr target = roomCloud();
  Eigen::Matrix4f truth = Eigen::Matrix4f::Identity();
  truth.block<3, 3>(0, 0) = Eigen::AngleAxisf(0.1F, Eigen::Vector3f::UnitZ()).toRotationMatrix();
  truth.block<3, 1>(0, 3) = Eigen::Vector3f(1.2F, -0.9F, 0.1F);
  Cloud::Ptr source(new Cloud);
  pcl::transformPointCloud(*target, *source, Eigen::Matrix4f(truth.inverse()));

  const auto align = [&](const std::string & method, const Eigen::Matrix4f & guess) {
      auto registration = backend_core::makeLoopRegistration(method, 5.0, 1, 0.5, 1e-4, 1.0);
      registration->setInputTarget(target);
      registration->setInputSource(source);
      Cloud aligned;
      registration->align(aligned, guess);
      return registration;
    };
  const Eigen::Matrix4f identity = Eigen::Matrix4f::Identity();
  const auto ndt = align("NDT", identity);
  const auto both = align("NDT_SMALL_GICP", identity);
  ASSERT_TRUE(both->hasConverged());
  EXPECT_LT(translationError(both->getFinalTransformation(), truth), 0.01F);
  // The coarse cells alone leave the loop centimetres off, or this method has no purpose.
  EXPECT_GT(translationError(ndt->getFinalTransformation(), truth), 0.02F);

  // The refinement's Hessian is the registration's, so the adapter reports a covariance.
  const auto * gicp =
    dynamic_cast<const small_gicp::RegistrationPCL<pcl::PointXYZI, pcl::PointXYZI> *>(both.get());
  ASSERT_NE(gicp, nullptr);
  EXPECT_GT(gicp->getFinalHessian().trace(), 0.0);

  // With no overlap at all there is nothing to refine: not converged, rather than NDT's pose.
  Eigen::Matrix4f away = Eigen::Matrix4f::Identity();
  away(0, 3) = 500.0F;
  EXPECT_FALSE(align("NDT_SMALL_GICP", away)->hasConverged());

  GraphSlamApplicationConfig config;
  config.registration_method = "NDT_SMALL_GICP";
  EXPECT_NO_THROW(static_cast<void>(GraphSlamApplication(config)));
}

// Registering against targets A, B, A, B, A with one registration (which keeps the state of earlier
// targets) gives bit for bit what a new registration gives for each pair.
TEST(GraphSlamApplication, SmallGicpKeptTargetsGiveTheSameResults)
{
  const Cloud::Ptr target_a = cornerCloud();
  Eigen::Matrix4f move_b = Eigen::Matrix4f::Identity();
  move_b.block<3, 3>(0, 0) =
    Eigen::AngleAxisf(0.3F, Eigen::Vector3f::UnitZ()).toRotationMatrix();
  move_b.block<3, 1>(0, 3) = Eigen::Vector3f(1.0F, -0.5F, 0.2F);
  Cloud::Ptr target_b(new Cloud);
  pcl::transformPointCloud(*target_a, *target_b, move_b);
  Eigen::Matrix4f shift = Eigen::Matrix4f::Identity();
  shift.block<3, 1>(0, 3) = Eigen::Vector3f(0.05F, -0.03F, 0.02F);
  Cloud::Ptr source_a(new Cloud);
  pcl::transformPointCloud(*target_a, *source_a, shift);
  Cloud::Ptr source_b(new Cloud);
  pcl::transformPointCloud(*target_b, *source_b, shift);

  const auto kept = backend_core::makeLoopRegistration("SMALL_GICP", 2.0, 1, 0.5, 1e-5);
  ASSERT_TRUE(kept);
  const auto * caching =
    dynamic_cast<const backend_core::TargetCachingSmallGicp<pcl::PointXYZI> *>(kept.get());
  ASSERT_NE(caching, nullptr);
  for (int round = 0; round < 5; ++round) {
    const bool use_a = round % 2 == 0;
    const Cloud::Ptr & target = use_a ? target_a : target_b;
    const Cloud::Ptr & source = use_a ? source_a : source_b;
    const auto fresh = backend_core::makeLoopRegistration("SMALL_GICP", 2.0, 1, 0.5, 1e-5);
    Cloud kept_aligned;
    Cloud fresh_aligned;
    kept->setInputTarget(target);
    kept->setInputSource(source);
    kept->align(kept_aligned, Eigen::Matrix4f::Identity());
    fresh->setInputTarget(target);
    fresh->setInputSource(source);
    fresh->align(fresh_aligned, Eigen::Matrix4f::Identity());
    ASSERT_TRUE(kept->hasConverged());
    EXPECT_EQ(kept->getFinalTransformation(), fresh->getFinalTransformation()) << round;
    EXPECT_EQ(kept->getFitnessScore(), fresh->getFitnessScore()) << round;
    const auto * fresh_gicp =
      dynamic_cast<const backend_core::TargetCachingSmallGicp<pcl::PointXYZI> *>(fresh.get());
    ASSERT_NE(fresh_gicp, nullptr);
    EXPECT_EQ(caching->getFinalHessian(), fresh_gicp->getFinalHessian()) << round;
  }
  // A and B are kept; the current target (A) is kept as well.
  EXPECT_EQ(caching->keptTargetCount(), 2U);
}

// The search within the correspondence distance gives small_gicp's own result to the bit, also from
// starts far off the target, where nearly every point has no partner.
TEST(GraphSlamApplication, SmallGicpBoundedSearchGivesTheSameResults)
{
  std::mt19937 random(5);
  std::uniform_real_distribution<float> across(-15.0F, 15.0F);
  std::uniform_real_distribution<float> height(0.0F, 4.0F);
  std::normal_distribution<float> noise(0.0F, 0.02F);
  Cloud::Ptr target(new Cloud);
  for (int i = 0; i < 4000; ++i) {
    pcl::PointXYZI point;
    const float a = across(random);
    switch (i % 4) {
      case 0: point.getVector3fMap() = Eigen::Vector3f(a, across(random), noise(random)); break;
      case 1: point.getVector3fMap() = Eigen::Vector3f(a, 6.0F + noise(random), height(random));
        break;
      case 2: point.getVector3fMap() = Eigen::Vector3f(-9.0F + noise(random), a, height(random));
        break;
      default: point.getVector3fMap() = Eigen::Vector3f(
          4.0F + 0.3F * std::cos(a), -5.0F + 0.3F * std::sin(a), height(random));
    }
    target->push_back(point);
  }
  using SmallGicp = small_gicp::RegistrationPCL<pcl::PointXYZI, pcl::PointXYZI>;
  for (const float away : {0.05F, 0.3F, 1.5F, 8.0F, 40.0F}) {
    Eigen::Matrix4f shift = Eigen::Matrix4f::Identity();
    shift.block<3, 3>(0, 0) =
      Eigen::AngleAxisf(0.02F * away, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    shift.block<3, 1>(0, 3) = Eigen::Vector3f(away, -0.5F * away, 0.1F * away);
    Cloud::Ptr source(new Cloud);
    pcl::transformPointCloud(*target, *source, shift);
    const auto bounded = backend_core::makeLoopRegistration("SMALL_GICP", 2.0, 1, 0.5, 1e-4);
    const auto * bounded_gicp = dynamic_cast<const SmallGicp *>(bounded.get());
    ASSERT_NE(bounded_gicp, nullptr);
    SmallGicp plain;
    plain.setRegistrationType("GICP");
    plain.setNumThreads(1);
    plain.setMaxCorrespondenceDistance(bounded->getMaxCorrespondenceDistance());
    plain.setTransformationEpsilon(bounded->getTransformationEpsilon());
    plain.setMaximumIterations(bounded->getMaximumIterations());
    Cloud aligned;
    bounded->setInputTarget(target);
    bounded->setInputSource(source);
    bounded->align(aligned, Eigen::Matrix4f::Identity());
    plain.setInputTarget(target);
    plain.setInputSource(source);
    plain.align(aligned, Eigen::Matrix4f::Identity());
    EXPECT_EQ(bounded->getFinalTransformation(), plain.getFinalTransformation()) << away;
    EXPECT_EQ(bounded->hasConverged(), plain.hasConverged()) << away;
    EXPECT_EQ(bounded_gicp->getFinalHessian(), plain.getFinalHessian()) << away;
    EXPECT_EQ(
      bounded_gicp->getRegistrationResult().num_inliers,
      plain.getRegistrationResult().num_inliers) << away;
    EXPECT_EQ(
      bounded_gicp->getRegistrationResult().iterations,
      plain.getRegistrationResult().iterations) << away;
  }
}

}  // namespace
TEST(LoopSearchPoses, OptimizedPosesAreCarriedOnByTheOdometry)
{
  std::vector<graphslam::backend_core::SubmapMeta> odometry(4);
  for (std::size_t i = 0; i < odometry.size(); ++i) {
    odometry[i].pose.translation() = Eigen::Vector3d(10.0 * static_cast<double>(i), 0.0, 0.0);
    odometry[i].travel_distance = 10.0 * static_cast<double>(i);
  }
  graphslam::LoopSearchPoses poses;
  auto submaps = odometry;
  poses.apply(submaps);  // nothing optimized yet
  EXPECT_TRUE(submaps[3].pose.isApprox(odometry[3].pose));

  // The optimization turned the third submap left by 90 degrees and moved it.
  std::vector<Eigen::Isometry3d> optimized(3, Eigen::Isometry3d::Identity());
  optimized[1].translation() = Eigen::Vector3d(9.0, 0.0, 0.0);
  optimized[2].translation() = Eigen::Vector3d(18.0, 1.0, 0.0);
  optimized[2].linear() = Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).matrix();
  poses.update(optimized);
  poses.apply(submaps);
  EXPECT_TRUE(submaps[1].pose.translation().isApprox(Eigen::Vector3d(9.0, 0.0, 0.0)));
  EXPECT_TRUE(submaps[2].pose.translation().isApprox(Eigen::Vector3d(18.0, 1.0, 0.0)));
  EXPECT_TRUE(submaps[3].pose.translation().isApprox(Eigen::Vector3d(18.0, 11.0, 0.0)));
  EXPECT_DOUBLE_EQ(submaps[3].travel_distance, 30.0);

  // A query that sees fewer submaps than were optimized.
  submaps.assign(odometry.begin(), odometry.begin() + 2);
  poses.apply(submaps);
  EXPECT_TRUE(submaps[1].pose.translation().isApprox(Eigen::Vector3d(9.0, 0.0, 0.0)));
}

// A 600 m square driven twice, bent by a constant heading error; loops tie the second lap to the
// first.
static std::vector<pose_graph::SubmapNode> makeBentLaps()
{
  std::vector<pose_graph::SubmapNode> submaps(400);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  for (std::size_t i = 0; i < submaps.size(); ++i) {
    submaps[i].pose = pose;
    const double turn = (i % 50 == 49 ? M_PI / 2.0 : 0.0) + 2e-4;
    pose = pose * Eigen::Translation3d(3.0, 0.0, 0.01) *
      Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitZ());
  }
  return submaps;
}

static std::vector<pose_graph::LoopConstraint> makeLapLoops(int count)
{
  std::vector<pose_graph::LoopConstraint> loops;
  for (int k = 0; k < count; ++k) {
    pose_graph::LoopConstraint loop;
    loop.from = 10 * k;
    loop.to = loop.from + 200;
    loop.fitness_score = 0.1;
    loops.push_back(loop);
  }
  return loops;
}

static double largestDistance(
  const std::vector<Eigen::Isometry3d> & a, const std::vector<Eigen::Isometry3d> & b)
{
  double largest = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    largest = std::max(largest, (a[i].translation() - b[i].translation()).norm());
  }
  return largest;
}

TEST(LoopSearchPoses, ResumedAfterEachLoopReachesTheSolutionFromTheOdometry)
{
  const std::vector<pose_graph::SubmapNode> laps = makeBentLaps();
  for (const char * kernel : {"NONE", "HUBER"}) {
    pose_graph::LoopEdgeConfig loop_config;
    loop_config.robust_kernel_type = kernel;
    LoopSearchPoses latest;
    for (int count = 1; count <= 15; ++count) {
      const std::vector<pose_graph::LoopConstraint> loops = makeLapLoops(count);
      std::vector<pose_graph::SubmapNode> submaps(laps.begin(), laps.begin() + loops.back().to + 1);
      const auto solve = [&](const pose_graph::SolverConfig & solver) {
          return pose_graph::optimizePoseGraph(
            submaps, loops, {}, {}, pose_graph::AdjacentEdgeConfig{}, loop_config,
            pose_graph::ImuEdgeConfig{}, pose_graph::Chi2Collection::NONE, true, 100, {}, 0, false,
            solver).poses;
        };
      const std::vector<Eigen::Isometry3d> from_odometry = solve({});
      EXPECT_EQ(latest.startFrom(submaps), count > 1);
      const std::vector<Eigen::Isometry3d> resumed = solve(pose_graph::resumedSolverConfig());
      EXPECT_LT(largestDistance(from_odometry, resumed), 0.005) << kernel << " loop " << count;
      latest.update(resumed);
    }
  }
}

TEST(LoopSearchPoses, StartFromKeepsTheFirstSubmapAndCarriesOnTheOdometry)
{
  std::vector<pose_graph::SubmapNode> nodes(3);
  nodes[0].pose.translation() = Eigen::Vector3d(5.0, 0.0, 0.0);
  nodes[1].pose.translation() = Eigen::Vector3d(6.0, 0.0, 0.0);
  nodes[2].pose.translation() = Eigen::Vector3d(7.0, 0.0, 0.0);
  LoopSearchPoses poses;
  EXPECT_FALSE(poses.startFrom(nodes));
  EXPECT_FALSE(nodes[1].has_estimate);

  std::vector<Eigen::Isometry3d> optimized(2, Eigen::Isometry3d::Identity());
  optimized[1].translation() = Eigen::Vector3d(0.0, 1.0, 0.0);
  optimized[1].linear() = Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).matrix();
  poses.update(optimized);
  ASSERT_TRUE(poses.startFrom(nodes));
  EXPECT_TRUE(nodes[0].estimate.isApprox(nodes[0].pose));
  EXPECT_TRUE(nodes[1].estimate.translation().isApprox(Eigen::Vector3d(5.0, 1.0, 0.0)));
  EXPECT_TRUE(nodes[2].estimate.translation().isApprox(Eigen::Vector3d(5.0, 2.0, 0.0)));
}

TEST(LoopSearchPoses, StartFromKeepsWhereTheAnchorsPutAFreeGraph)
{
  std::vector<pose_graph::SubmapNode> nodes(2);
  nodes[0].pose.translation() = Eigen::Vector3d(5.0, 0.0, 0.0);
  nodes[1].pose.translation() = Eigen::Vector3d(6.0, 0.0, 0.0);
  const std::vector<Eigen::Isometry3d> optimized(1, Eigen::Isometry3d::Identity());
  LoopSearchPoses poses;
  poses.update(optimized, false);
  ASSERT_TRUE(poses.startFrom(nodes, false));
  EXPECT_TRUE(nodes[0].estimate.isApprox(optimized[0]));
  EXPECT_TRUE(nodes[1].estimate.translation().isApprox(Eigen::Vector3d(1.0, 0.0, 0.0)));

  // The solution before was held at its first submap, so it is not where the anchors are.
  poses.update(optimized, true);
  ASSERT_TRUE(poses.startFrom(nodes, false));
  EXPECT_TRUE(nodes[0].estimate.isApprox(nodes[0].pose));
  EXPECT_TRUE(nodes[1].estimate.translation().isApprox(Eigen::Vector3d(6.0, 0.0, 0.0)));
}

// With anchors the whole graph is free, and each optimization gets the odometry in another frame
// (GNSS yaw alignment). The first one here has no anchors yet.
TEST(LoopSearchPoses, ResumedWithAnchorsReachesTheSolutionFromTheOdometry)
{
  const std::vector<pose_graph::SubmapNode> laps = makeBentLaps();
  LoopSearchPoses latest;
  for (int count = 1; count <= 15; ++count) {
    const std::vector<pose_graph::LoopConstraint> loops = makeLapLoops(count);
    std::vector<pose_graph::SubmapNode> submaps(laps.begin(), laps.begin() + loops.back().to + 1);
    const bool anchored = count > 1;
    std::vector<pose_graph::GnssConstraint> anchors;
    if (anchored) {
      // On the bent path of the odometry, so that they disagree with the loops.
      for (std::size_t i = 0; i < submaps.size(); i += 5) {
        pose_graph::GnssConstraint anchor;
        anchor.submap_index = static_cast<int>(i);
        anchor.position = submaps[i].pose.translation() +
          Eigen::Vector3d(100.0, 50.0 + static_cast<double>(i % 3), 0.0);
        anchor.info_diag = Eigen::Vector3d(0.04, 0.04, 0.004);
        anchor.robust_kernel_delta = 2.0;
        anchors.push_back(anchor);
      }
      const Eigen::Isometry3d frame = Eigen::Translation3d(100.0 + count, 50.0, 0.0) *
        Eigen::Isometry3d(Eigen::AngleAxisd(0.01 * count, Eigen::Vector3d::UnitZ()));
      for (pose_graph::SubmapNode & node : submaps) {
        node.pose = frame * node.pose;
      }
    }
    const auto solve = [&](const pose_graph::SolverConfig & solver) {
        return pose_graph::optimizePoseGraph(
          submaps, loops, {}, anchors, pose_graph::AdjacentEdgeConfig{},
          pose_graph::LoopEdgeConfig{}, pose_graph::ImuEdgeConfig{},
          pose_graph::Chi2Collection::NONE, !anchored, 100, {}, 0, false, solver).poses;
      };
    const std::vector<Eigen::Isometry3d> from_odometry = solve({});
    latest.startFrom(submaps, !anchored);
    const std::vector<Eigen::Isometry3d> resumed = solve(pose_graph::resumedSolverConfig());
    EXPECT_LT(largestDistance(from_odometry, resumed), 0.005) << "loop " << count;
    latest.update(resumed, !anchored);
  }
}

}  // namespace graphslam
