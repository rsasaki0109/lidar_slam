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

// A synthetic two-storey building whose storeys are identical (a ring corridor with the same
// pillars on both), driven through the real backend (GraphSlamApplication: ScanContext and
// distance candidates, GICP, the loop gates, g2o) with drifting odometry: ground floor, an
// elevator ride up, the upper floor, a ride down, the ground floor again. ScanContext keeps no
// absolute height, so every upper-floor submap matches the one below it. The test compares
// multi_floor_loop_gate off and on: loop edges between the two storeys (by ground truth),
// loop edges within a storey, and the optimized trajectory's error.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <pcl/common/transforms.h>  // NOLINT(build/include_order)

#include "graph_based_slam/graph_slam_application.hpp"

namespace graphslam
{
namespace
{

using Cloud = pcl::PointCloud<pcl::PointXYZI>;

constexpr double kStoreyHeight = 3.0;
constexpr double kWallHeight = 2.6;
constexpr double kSensorHeight = 1.0;
constexpr double kRange = 12.0;
constexpr double kSubmapSpacing = 2.0;

struct Building
{
  // Points of every storey, generated once.
  std::vector<Eigen::Vector3d> points;
};

void addWall(
  std::vector<Eigen::Vector3d> & points, const Eigen::Vector2d & a, const Eigen::Vector2d & b,
  double z0, double height, double step)
{
  const double length = (b - a).norm();
  const int n = std::max(1, static_cast<int>(length / step));
  const int m = std::max(1, static_cast<int>(height / step));
  for (int i = 0; i <= n; ++i) {
    const Eigen::Vector2d p = a + (b - a) * (static_cast<double>(i) / n);
    for (int k = 0; k <= m; ++k) {
      points.emplace_back(p.x(), p.y(), z0 + height * k / m);
    }
  }
}

void addPillar(std::vector<Eigen::Vector3d> & points, double x, double y, double z0)
{
  const double h = 0.25;
  addWall(points, {x - h, y - h}, {x + h, y - h}, z0, kWallHeight, 0.4);
  addWall(points, {x + h, y - h}, {x + h, y + h}, z0, kWallHeight, 0.4);
  addWall(points, {x + h, y + h}, {x - h, y + h}, z0, kWallHeight, 0.4);
  addWall(points, {x - h, y + h}, {x - h, y - h}, z0, kWallHeight, 0.4);
}

bool inCorridor(double x, double y)
{
  const bool outer = x >= 0.0 && x <= 40.0 && y >= 0.0 && y <= 20.0;
  const bool inner = x > 2.0 && x < 38.0 && y > 2.0 && y < 18.0;
  return outer && !inner;
}

Building makeBuilding()
{
  Building b;
  for (int storey = 0; storey < 2; ++storey) {
    const double z0 = storey * kStoreyHeight;
    // Outer and inner walls of the ring corridor (2 m wide).
    const std::vector<Eigen::Vector2d> outer {{0, 0}, {40, 0}, {40, 20}, {0, 20}, {0, 0}};
    const std::vector<Eigen::Vector2d> inner {{2, 2}, {38, 2}, {38, 18}, {2, 18}, {2, 2}};
    for (std::size_t i = 0; i + 1 < outer.size(); ++i) {
      addWall(b.points, outer[i], outer[i + 1], z0, kWallHeight, 0.4);
      addWall(b.points, inner[i], inner[i + 1], z0, kWallHeight, 0.4);
    }
    // Pillars and alcove posts, deliberately irregular so the ring has no symmetry.
    const std::vector<Eigen::Vector2d> pillars {
      {6.0, 0.4}, {13.0, 1.6}, {21.0, 0.4}, {27.5, 1.6}, {33.0, 0.4}, {39.6, 6.0},
      {38.4, 11.5}, {39.6, 15.0}, {31.0, 19.6}, {24.0, 18.4}, {16.5, 19.6}, {8.0, 18.4},
      {0.4, 14.0}, {1.6, 9.0}, {0.4, 4.5}};
    for (const auto & p : pillars) {
      addPillar(b.points, p.x(), p.y(), z0);
    }
    // Floor slab and ceiling of the corridor.
    for (double x = 0.0; x <= 40.0; x += 0.8) {
      for (double y = 0.0; y <= 20.0; y += 0.8) {
        if (inCorridor(x, y)) {
          b.points.emplace_back(x, y, z0);
          b.points.emplace_back(x, y, z0 + kWallHeight);
        }
      }
    }
  }
  return b;
}

struct Route
{
  std::vector<Eigen::Isometry3d> truth;
  // Ground-truth storey of each submap; -1 in the elevator.
  std::vector<int> storey;
};

Eigen::Isometry3d poseAt(const Eigen::Vector3d & position, double yaw)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  pose.translation() = position;
  return pose;
}

// Submaps every kSubmapSpacing along the corridor centreline through the given corners.
void walk(Route & route, const std::vector<Eigen::Vector2d> & corners, int storey)
{
  const double z = storey * kStoreyHeight + kSensorHeight;
  double carry = 0.0;
  for (std::size_t i = 0; i + 1 < corners.size(); ++i) {
    const Eigen::Vector2d a = corners[i];
    const Eigen::Vector2d d = corners[i + 1] - a;
    const double length = d.norm();
    const double yaw = std::atan2(d.y(), d.x());
    for (double s = carry; s < length; s += kSubmapSpacing) {
      const Eigen::Vector2d p = a + d * (s / length);
      route.truth.push_back(poseAt({p.x(), p.y(), z}, yaw));
      route.storey.push_back(storey);
      carry = s + kSubmapSpacing - length;
    }
  }
}

void ride(Route & route, const Eigen::Vector2d & at, double yaw, int from, int to)
{
  const double z0 = from * kStoreyHeight + kSensorHeight;
  const double z1 = to * kStoreyHeight + kSensorHeight;
  for (int i = 1; i < 3; ++i) {
    route.truth.push_back(poseAt({at.x(), at.y(), z0 + (z1 - z0) * i / 3.0}, yaw));
    route.storey.push_back(-1);
  }
}

Route makeRoute()
{
  Route r;
  const std::vector<Eigen::Vector2d> loop_from_sw {{1, 1}, {39, 1}, {39, 19}, {1, 19}, {1, 1},
    {39, 1}};
  const std::vector<Eigen::Vector2d> loop_from_se {{39, 1}, {39, 19}, {1, 19}, {1, 1}, {39, 1}};
  walk(r, loop_from_sw, 0);  // a full loop and the south side again
  ride(r, {39, 1}, 0.0, 0, 1);
  walk(r, loop_from_se, 1);  // a full loop upstairs
  ride(r, {39, 1}, 0.0, 1, 0);
  walk(r, {{39, 1}, {39, 19}, {1, 19}}, 0);  // back on the ground floor
  return r;
}

// The submap cloud in the submap frame: what a sensor at `pose` sees within kRange, limited
// to its own storey (the slabs block the view; in the elevator, a window around the cabin).
Cloud::Ptr scan(const Building & b, const Eigen::Isometry3d & pose, int storey, std::mt19937 & rng)
{
  std::uniform_real_distribution<double> noise(-0.01, 0.01);
  const Eigen::Vector3d origin = pose.translation();
  double z_min = origin.z() - 1.2;
  double z_max = origin.z() + 1.8;
  if (storey >= 0) {
    z_min = storey * kStoreyHeight - 0.05;
    z_max = storey * kStoreyHeight + kWallHeight + 0.05;
  }
  const Eigen::Isometry3d world_to_local = pose.inverse();
  Cloud::Ptr cloud(new Cloud);
  for (const auto & p : b.points) {
    if (p.z() < z_min || p.z() > z_max || (p - origin).head<2>().norm() > kRange) {
      continue;
    }
    const Eigen::Vector3d q =
      world_to_local * (p + Eigen::Vector3d(noise(rng), noise(rng), noise(rng)));
    pcl::PointXYZI point;
    point.x = static_cast<float>(q.x());
    point.y = static_cast<float>(q.y());
    point.z = static_cast<float>(q.z());
    point.intensity = 1.0F;
    cloud->push_back(point);
  }
  return cloud;
}

// Odometry: every step's relative motion with a heading bias, a climb bias and a scale error.
std::vector<Eigen::Isometry3d> odometry(const std::vector<Eigen::Isometry3d> & truth)
{
  std::vector<Eigen::Isometry3d> odom {truth.front()};
  for (std::size_t i = 1; i < truth.size(); ++i) {
    Eigen::Isometry3d step = truth[i - 1].inverse() * truth[i];
    step.translation() *= 1.01;
    step.translation().z() += 0.004;
    step.linear() = step.linear() *
      Eigen::AngleAxisd(0.0012, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    odom.push_back(odom.back() * step);
  }
  return odom;
}

struct Outcome
{
  int cross_storey_loops {0};
  int same_storey_loops {0};
  int elevator_loops {0};
  double rmse_m {0.0};
  double max_z_error_m {0.0};
};

double rmse(const std::vector<Eigen::Isometry3d> & a, const std::vector<Eigen::Isometry3d> & b)
{
  double sum = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    sum += (a[i].translation() - b[i].translation()).squaredNorm();
  }
  return std::sqrt(sum / static_cast<double>(a.size()));
}

Outcome run(const Building & building, const Route & route, bool gate)
{
  const std::vector<Eigen::Isometry3d> odom = odometry(route.truth);
  std::mt19937 rng(42);
  std::vector<Cloud::Ptr> clouds;
  for (std::size_t i = 0; i < route.truth.size(); ++i) {
    clouds.push_back(scan(building, route.truth[i], route.storey[i], rng));
  }
  std::vector<backend_core::SubmapMeta> metas(odom.size());
  double travel = 0.0;
  for (std::size_t i = 0; i < odom.size(); ++i) {
    if (i > 0) {
      travel += (odom[i].translation() - odom[i - 1].translation()).norm();
    }
    metas[i].pose = Eigen::Affine3d(odom[i].matrix());
    metas[i].travel_distance = travel;
    metas[i].content_revision = i + 1;
  }

  // ros/lidarslam/param/lidarslam_mid360_rko_graph.yaml (the MID-360 + RKO-LIO preset), with
  // ScanContext on and every query searched.
  GraphSlamApplicationConfig config;
  config.registration_method = "NDT";
  config.ndt_resolution = 5.0;
  config.voxel_leaf_size = 0.2;
  config.loop_edge_dedup_index_window = 20;
  config.descriptors.use_scan_context = true;
  config.loop_search.search_submap_num = 5;
  config.loop_search.target_voxel_leaf_size = 0.2;
  config.loop_search.aggregator.distance_loop_closure = 100.0;
  config.loop_search.aggregator.range_of_searching_loop_closure = 50.0;
  config.loop_search.aggregator.max_loop_candidate_count = 3;
  config.loop_search.aggregator.scan_context_threshold = 0.45;
  config.loop_search.gates.generic_score_threshold = 15.0;
  config.loop_search.gates.max_translation_m = 15.0;
  config.loop_search.gates.max_rotation_deg = 45.0;
  config.loop_search.multi_floor_loop_gate = gate;
  config.loop_search.aggregator.debug = std::getenv("MULTI_FLOOR_SCENARIO_LOG") != nullptr;
  GraphSlamApplication application(config);
  const auto provider = [&clouds](int index) {
      return Cloud::Ptr(new Cloud(*clouds[static_cast<std::size_t>(index)]));
    };
  const auto events = application.processSubmaps(metas, provider);
  if (std::getenv("MULTI_FLOOR_SCENARIO_LOG") != nullptr) {
    for (const auto & event : events) {
      for (const auto & line : event.search_output.logs) {
        std::printf("[q%d] %s\n", event.query_index, line.text.c_str());
      }
    }
  }

  Outcome outcome;
  for (const auto & edge : application.stateSnapshot().loop_edges) {
    const int a = route.storey[static_cast<std::size_t>(edge.pair_id.first)];
    const int b = route.storey[static_cast<std::size_t>(edge.pair_id.second)];
    if (a < 0 || b < 0) {
      ++outcome.elevator_loops;
    } else if (a != b) {
      ++outcome.cross_storey_loops;
    } else {
      ++outcome.same_storey_loops;
    }
  }
  PoseGraphRequest request;
  request.submaps.resize(odom.size());
  for (std::size_t i = 0; i < odom.size(); ++i) {
    request.submaps[i].pose = odom[i];
  }
  request.adjacent_config.info_weight = 1000.0;
  request.loop_config.info_weight = 200.0;
  request.iterations = 20;
  const auto optimized = application.optimize(request).poses;
  outcome.rmse_m = rmse(optimized, route.truth);
  for (std::size_t i = 0; i < optimized.size(); ++i) {
    outcome.max_z_error_m = std::max(
      outcome.max_z_error_m,
      std::abs(optimized[i].translation().z() - route.truth[i].translation().z()));
  }
  return outcome;
}

TEST(MultiFloorScenario, GateKeepsIdenticalStoreysApart)
{
  const Building building = makeBuilding();
  const Route route = makeRoute();
  const Outcome odom_only {0, 0, 0, rmse(odometry(route.truth), route.truth), 0.0};
  const Outcome off = run(building, route, false);
  const Outcome on = run(building, route, true);

  std::printf(
    "\nsubmaps: %zu\n"
    "| run | cross-storey loops | same-storey loops | elevator loops | RMSE [m] | max |dz| [m] |\n"
    "| --- | ---: | ---: | ---: | ---: | ---: |\n"
    "| odometry | - | - | - | %.3f | - |\n"
    "| gate off | %d | %d | %d | %.3f | %.3f |\n"
    "| gate on | %d | %d | %d | %.3f | %.3f |\n",
    route.truth.size(), odom_only.rmse_m,
    off.cross_storey_loops, off.same_storey_loops, off.elevator_loops, off.rmse_m,
    off.max_z_error_m,
    on.cross_storey_loops, on.same_storey_loops, on.elevator_loops, on.rmse_m, on.max_z_error_m);

  // Identical storeys do alias without the gate.
  EXPECT_GT(off.cross_storey_loops, 0);
  // The gate refuses every one of them and keeps the loops within each storey.
  EXPECT_EQ(on.cross_storey_loops, 0);
  EXPECT_GT(on.same_storey_loops, 0);
  EXPECT_LT(on.rmse_m, odom_only.rmse_m);
  EXPECT_LT(on.max_z_error_m, 0.5 * kStoreyHeight);
}

}  // namespace
}  // namespace graphslam
