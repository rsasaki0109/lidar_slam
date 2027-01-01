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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "graph_based_slam/joint_registration.hpp"
#include "graph_based_slam/live_joint_registration.hpp"

namespace jr = graphslam::joint_registration;
namespace pg = graphslam::pose_graph;

namespace
{

// The inside of a 12 x 8 x 3 m room with two boxes, seen from `pose`; jitter instead of noise.
jr::Points scanOf(const Eigen::Isometry3d & pose, double reads_high = 0.0)
{
  struct Box {Eigen::Vector3d low, high;};
  const std::vector<Box> boxes {
    {{2.0, 2.0, -1.0}, {3.0, 3.5, 1.0}}, {{-4.0, -3.0, -1.0}, {-2.5, -2.0, 0.5}}};
  const Eigen::Vector3d low(-6.0, -4.0, -1.0), high(6.0, 4.0, 2.0);
  const Eigen::Vector3d origin = pose.translation();
  jr::Points points;
  for (int i = 0; i < 180; ++i) {
    for (int j = -20; j <= 20; ++j) {
      const double azimuth = (i * 2.0 + 0.3) * M_PI / 180.0;
      const double elevation = (j * 2.0 + 0.1) * M_PI / 180.0;
      const Eigen::Vector3d local(std::cos(elevation) * std::cos(azimuth),
        std::cos(elevation) * std::sin(azimuth), std::sin(elevation));
      const Eigen::Vector3d ray = pose.linear() * local;
      double range = 1e9;
      for (int k = 0; k < 3; ++k) {
        const double wall = ray(k) > 0.0 ? high(k) : low(k);
        range = std::min(range, (wall - origin(k)) / (std::abs(ray(k)) < 1e-12 ? 1e-12 : ray(k)));
      }
      for (const Box & box : boxes) {
        const Eigen::Array3d a = (box.low - origin).array() / ray.array();
        const Eigen::Array3d b = (box.high - origin).array() / ray.array();
        const double near = a.min(b).maxCoeff(), far = a.max(b).minCoeff();
        if (near <= far && near > 0.0) {range = std::min(range, near);}
      }
      const Eigen::Vector3d measured(std::cos(elevation + reads_high) * std::cos(azimuth),
        std::cos(elevation + reads_high) * std::sin(azimuth), std::sin(elevation + reads_high));
      points.push_back(measured * (range + 0.005 * std::sin(7.0 * i + 3.0 * j)));
    }
  }
  return points;
}

struct Drive
{
  std::vector<Eigen::Isometry3d> truth;
  std::vector<Eigen::Isometry3d> odometry;
  std::vector<jr::Points> clouds;
};

// Twice round the room; the odometry turns a little too far at each step.
Drive twiceRound(double yaw_error, double reads_high = 0.0)
{
  Drive drive;
  Eigen::Isometry3d drifted = Eigen::Isometry3d::Identity();
  for (int i = 0; i < 32; ++i) {
    const double angle = i * 2.0 * M_PI / 16.0;
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(
      0.8 + 3.6 * std::cos(angle), -0.2 + 1.7 * std::sin(angle), 0.0);
    pose.linear() = Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    if (i == 0) {
      drifted = pose;
    } else {
      drifted = drifted * (drive.truth.back().inverse() * pose) *
        Eigen::AngleAxisd(yaw_error, Eigen::Vector3d::UnitZ());
    }
    drive.truth.push_back(pose);
    drive.odometry.push_back(drifted);
    drive.clouds.push_back(scanOf(pose, reads_high));
  }
  return drive;
}

jr::Solve poseGraph(const std::vector<Eigen::Isometry3d> & odometry)
{
  return [odometry](
    const std::vector<pg::RegistrationConstraint> & constraints, const jr::Poses & poses) {
           std::vector<pg::SubmapNode> nodes(odometry.size());
           for (std::size_t i = 0; i < nodes.size(); ++i) {
             nodes[i].pose = odometry[i];
             nodes[i].has_estimate = true;
             nodes[i].estimate = poses[i];
           }
           pg::AdjacentEdgeConfig adjacent;
           adjacent.split_trans_rot = true;
           adjacent.info_weight_trans = 1e4;
           adjacent.info_weight_rot = 1e6;
           return pg::optimizePoseGraphOnce(
             nodes, {}, {}, {}, adjacent, pg::LoopEdgeConfig(), pg::ImuEdgeConfig(),
             pg::Chi2Collection::NONE, true, 50, {}, 0, false, pg::resumedSolverConfig(),
             constraints).poses;
         };
}

double worstPosition(const jr::Poses & poses, const jr::Poses & truth)
{
  double worst = 0.0;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    worst = std::max(worst, (poses[i].translation() - truth[i].translation()).norm());
  }
  return worst;
}

}  // namespace

TEST(JointRegistration, TakesTheDriftOutWithoutAnyLoop)
{
  const Drive drive = twiceRound(0.15 * M_PI / 180.0);
  jr::Config config;
  config.min_travel = 10.0;
  const double before = worstPosition(drive.odometry, drive.truth);
  const jr::Result result =
    jr::refine(drive.clouds, drive.odometry, config, poseGraph(drive.odometry));
  EXPECT_TRUE(result.accepted) << result.status;
  EXPECT_GT(result.pairs.size(), 10U);
  EXPECT_GT(result.final_score, result.initial_score);
  EXPECT_GT(before, 0.1);
  EXPECT_LT(worstPosition(result.poses, drive.truth), 0.25 * before);
}

// Beams that read too high make every floor a cone; the offset is found with the poses.
TEST(JointRegistration, FindsTheElevationOffsetOfTheBeams)
{
  constexpr double kOffset = 0.5 * M_PI / 180.0;
  for (const double offset : {0.0, kOffset, -kOffset}) {
    const Drive drive = twiceRound(0.05 * M_PI / 180.0, offset);
    jr::Config config;
    config.min_travel = 10.0;
    config.information_scale = 0.1;
    const jr::Result with =
      jr::refine(drive.clouds, drive.odometry, config, poseGraph(drive.odometry));
    EXPECT_TRUE(with.accepted) << with.status;
    EXPECT_NEAR(with.elevation_offset, offset, 0.1 * kOffset);
    config.estimate_elevation = false;
    EXPECT_EQ(
      jr::refine(
        drive.clouds, drive.odometry, config, poseGraph(drive.odometry)).elevation_offset, 0.0);
  }
}

TEST(JointRegistration, DoesNotDependOnTheThreadCount)
{
  const Drive drive = twiceRound(0.15 * M_PI / 180.0);
  jr::Config config;
  config.min_travel = 10.0;
  config.max_rounds = 2;
  config.num_threads = 1;
  const jr::Result one =
    jr::refine(drive.clouds, drive.odometry, config, poseGraph(drive.odometry));
  config.num_threads = 4;
  const jr::Result four =
    jr::refine(drive.clouds, drive.odometry, config, poseGraph(drive.odometry));
  ASSERT_EQ(one.poses.size(), four.poses.size());
  for (std::size_t i = 0; i < one.poses.size(); ++i) {
    EXPECT_EQ(one.poses[i].matrix(), four.poses[i].matrix());
  }
}

TEST(JointRegistration, KeepsTheInputWithoutARevisit)
{
  Drive drive = twiceRound(0.01);
  drive.truth.resize(5);
  drive.odometry.resize(5);
  drive.clouds.resize(5);
  const jr::Result result =
    jr::refine(drive.clouds, drive.odometry, jr::Config(), poseGraph(drive.odometry));
  EXPECT_FALSE(result.accepted);
  EXPECT_EQ(result.status, "no_pairs");
  for (std::size_t i = 0; i < result.poses.size(); ++i) {
    EXPECT_EQ(result.poses[i].matrix(), drive.odometry[i].matrix());
  }
}

TEST(JointRegistration, KeepsTheInputWhenTheSolverMakesItWorse)
{
  const Drive drive = twiceRound(0.0);
  jr::Config config;
  config.min_travel = 10.0;
  const jr::Result result = jr::refine(
    drive.clouds, drive.odometry, config,
    [](const std::vector<pg::RegistrationConstraint> &, const jr::Poses & poses) {
      jr::Poses moved = poses;
      moved.back().translation().x() += 0.1;
      return moved;
    });
  EXPECT_FALSE(result.accepted);
  EXPECT_EQ(result.status, "no_improvement");
}

// The two sides of a wall lie in the same cell but are not the same surface.
TEST(JointRegistration, TellsTheSidesOfAWallApart)
{
  jr::detail::Cells cells;
  cells.inverse_size = 1.0;
  cells.cells[jr::detail::CellKey{0, 0, 0}][0].add({0.4, 0.5, 0.5}, {-1.0, 0.0, 0.0});
  cells.cells[jr::detail::CellKey{0, 0, 0}][0].finish();
  EXPECT_NE(cells.find({0.5, 0.5, 0.5}, {-1.0, 0.0, 0.0}, 0.5), nullptr);
  EXPECT_EQ(cells.find({0.5, 0.5, 0.5}, {1.0, 0.0, 0.0}, 0.5), nullptr);
}

// The edge is the same quadratic as the registration cost, also with rotation and translation.
TEST(JointRegistration, TheEdgeHasTheCostsHessian)
{
  jr::Linearization linear;
  Eigen::Matrix<double, 6, 6> root = Eigen::Matrix<double, 6, 6>::Identity();
  root(0, 4) = 0.3;
  root(2, 3) = -0.2;
  root(1, 5) = 0.1;
  linear.hessian = root.transpose() * root * 100.0;
  jr::Config config;
  config.information_scale = 1.0;
  const pg::RegistrationConstraint edge = jr::detail::toConstraint(
    jr::Pair(), linear, Eigen::Isometry3d::Identity(), config);
  EXPECT_TRUE(edge.relative_pose.isApprox(Eigen::Isometry3d::Identity(), 1e-12));
  jr::Vector6d step;
  step << 1e-4, -2e-4, 3e-4, 2e-4, 1e-4, -3e-4;
  const Eigen::Matrix<double, 6, 1> error =
    g2o::internal::toVectorMQT(jr::detail::expRight(step));
  EXPECT_NEAR(error.dot(edge.information * error), step.dot(linear.hessian * step), 1e-9);
}

namespace
{

// The newest pose after each submap, as a robot would have had it.
jr::Poses drivenLive(const Drive & drive, const jr::LiveConfig & config, double * offset = nullptr)
{
  jr::LiveJointRegistration live(config);
  jr::Poses newest;
  for (std::size_t i = 0; i < drive.clouds.size(); ++i) {
    live.add(drive.clouds[i]);
    const jr::Poses odometry(drive.odometry.begin(), drive.odometry.begin() + i + 1);
    live.update(live.predicted(odometry), false, false, poseGraph(odometry));
    newest.push_back(live.poses().back());
  }
  if (offset != nullptr) {*offset = live.elevationOffset();}
  return newest;
}

}  // namespace

TEST(LiveJointRegistration, CorrectsThePoseWhileDriving)
{
  const Drive drive = twiceRound(0.15 * M_PI / 180.0);
  jr::LiveConfig config;
  config.registration.min_travel = 10.0;
  const jr::Poses newest = drivenLive(drive, config);
  // Nothing to compare with in the first round.
  EXPECT_LT((newest[3].translation() - drive.odometry[3].translation()).norm(), 1e-6);
  EXPECT_LT(
    (newest.back().translation() - drive.truth.back().translation()).norm(),
    0.3 * (drive.odometry.back().translation() - drive.truth.back().translation()).norm());
  config.registration.num_threads = 1;
  const jr::Poses one = drivenLive(drive, config);
  for (std::size_t i = 0; i < one.size(); ++i) {
    EXPECT_EQ(one[i].matrix(), newest[i].matrix());
  }
}

TEST(LiveJointRegistration, FindsTheElevationOffsetOfTheBeams)
{
  constexpr double kOffset = 0.5 * M_PI / 180.0;
  jr::LiveConfig config;
  config.registration.min_travel = 10.0;
  config.registration.information_scale = 0.1;
  double offset = 0.0;
  drivenLive(twiceRound(0.05 * M_PI / 180.0, kOffset), config, &offset);
  EXPECT_NEAR(offset, kOffset, 0.15 * kOffset);
}

// Two passes 6 m apart in the odometry: only the poses the loop gives bring them together.
TEST(LiveJointRegistration, StartsAfreshFromTheLoop)
{
  Drive drive = twiceRound(0.05 * M_PI / 180.0);
  for (std::size_t i = 16; i < drive.odometry.size(); ++i) {
    drive.odometry[i] = Eigen::Translation3d(0.0, 0.0, 6.0) * drive.odometry[i];
  }
  jr::LiveConfig config;
  config.registration.min_travel = 10.0;
  jr::LiveJointRegistration live(config);
  for (const jr::Points & cloud : drive.clouds) {live.add(cloud);}
  live.update(live.predicted(drive.odometry), false, false, poseGraph(drive.odometry));
  jr::Poses looped = drive.odometry;
  jr::Poses odometry = drive.odometry;
  for (std::size_t i = 16; i < looped.size(); ++i) {
    odometry[i] = looped[i] = Eigen::Translation3d(0.0, 0.0, -6.0) * looped[i];
  }
  live.update(looped, true, true, poseGraph(odometry));
  EXPECT_GT(live.pairs(), 10U);
  EXPECT_LT(worstPosition(live.poses(), drive.truth), 0.08);
}

TEST(LiveJointRegistration, KeepsThePosesWhenTheSolverFails)
{
  const Drive drive = twiceRound(0.15 * M_PI / 180.0);
  jr::LiveConfig config;
  config.registration.min_travel = 10.0;
  jr::LiveJointRegistration live(config);
  for (const jr::Points & cloud : drive.clouds) {live.add(cloud);}
  live.update(
    drive.odometry, false, false,
    [](const std::vector<pg::RegistrationConstraint> &, const jr::Poses &) {return jr::Poses();});
  ASSERT_EQ(live.poses().size(), drive.odometry.size());
  EXPECT_LT(worstPosition(live.poses(), drive.odometry), 1e-12);
}
