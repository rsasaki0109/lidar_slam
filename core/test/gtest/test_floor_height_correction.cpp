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

#include <cmath>
#include <cstddef>
#include <vector>

#include <Eigen/Core>  // NOLINT(build/include_order)
#include <Eigen/Geometry>  // NOLINT(build/include_order)

#include "graph_based_slam/floor_height_correction.hpp"

namespace
{

namespace fhc = graphslam::floor_height_correction;

constexpr int kStay = 41;  // keyframes of one there-and-back walk, 1 m apart

struct Walk
{
  std::vector<Eigen::Vector3d> odometry;
  std::vector<double> heights;

  // 20 m out and back from the elevator; the odometry's z changes by `drift` along it.
  void stay(double odometry_z, double height, double drift = 0.0)
  {
    for (int i = 0; i < kStay; ++i) {
      const double x = i <= 20 ? i : 40 - i;
      odometry.emplace_back(x, 0.0, odometry_z + drift * i / (kStay - 1));
      heights.push_back(height);
    }
  }
};

TEST(FloorHeightCorrection, AnElevatorTheOdometryMissedSeparatesTheFloors)
{
  Walk walk;
  walk.stay(0.0, 100.0);
  walk.stay(0.0, 104.0);
  walk.stay(0.0, 108.0);
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights);
  EXPECT_EQ(result.corrected_transitions, 2);
  ASSERT_EQ(result.offsets.size(), walk.odometry.size());
  EXPECT_DOUBLE_EQ(result.offsets[0], 0.0);
  EXPECT_DOUBLE_EQ(result.offsets[kStay - 1], 0.0);
  EXPECT_NEAR(result.offsets[kStay], 4.0, 1e-9);
  EXPECT_NEAR(result.offsets[2 * kStay], 8.0, 1e-9);
}

TEST(FloorHeightCorrection, AFloorVisitedAgainIsPlacedOnItsFirstVisit)
{
  // The measured rides do not add up (+4.2, -3.8) and the odometry sank 0.5 m on the upper floor.
  Walk walk;
  walk.stay(0.0, 0.0);
  walk.stay(0.0, 4.2, -0.5);
  walk.stay(-0.5, 0.4);
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights);
  EXPECT_EQ(result.corrected_transitions, 2);
  // The measured change, floor against floor over the first 10 m, where the odometry has sunk by
  // 0.0625 m on average.
  EXPECT_NEAR(result.offsets[kStay], 4.2 + 0.0625, 1e-9);
  EXPECT_NEAR(walk.odometry[2 * kStay].z() + result.offsets[2 * kStay], 0.0, 1e-9);
}

TEST(FloorHeightCorrection, DriftAtTheEntranceOfAKnownFloorDoesNotMoveTheRestOfIt)
{
  Walk walk;
  walk.stay(0.0, 0.0);
  walk.stay(0.0, 4.0);
  walk.stay(0.0, 0.0);
  for (int i = 0; i < 10; ++i) {
    walk.odometry[2 * kStay + i].z() = 1.0 - 0.1 * i;
  }
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights);
  EXPECT_EQ(result.corrected_transitions, 2);
  EXPECT_NEAR(result.offsets.back(), 0.0, 1e-9);
}

TEST(FloorHeightCorrection, AKnownFloorEnteredFarAwayTakesTheMeasuredChange)
{
  Walk walk;
  walk.stay(0.0, 0.0);
  walk.stay(0.0, 4.0);
  walk.stay(0.0, 0.2);
  for (std::size_t i = 2 * kStay; i < walk.odometry.size(); ++i) {
    walk.odometry[i].y() += 50.0;
  }
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights);
  EXPECT_NEAR(result.offsets.back(), 0.2, 1e-9);
}

TEST(FloorHeightCorrection, StairsTheOdometryFollowedStayAsTheyAre)
{
  Walk walk;
  walk.stay(0.0, 0.0);
  for (int i = 1; i < 10; ++i) {
    walk.odometry.emplace_back(-i, 0.0, 0.35 * i);
    walk.heights.push_back(0.4 * i);
  }
  walk.stay(3.5, 4.0);
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights);
  EXPECT_EQ(result.corrected_transitions, 0);
  for (const double offset : result.offsets) {
    EXPECT_DOUBLE_EQ(offset, 0.0);
  }
}

TEST(FloorHeightCorrection, NoiseAndDriftWithinAFloorDoNotEnter)
{
  Walk walk;
  walk.stay(0.0, 0.0);
  for (std::size_t i = 0; i < walk.heights.size(); ++i) {
    walk.heights[i] = 0.01 * static_cast<double>(i) + (i % 2 == 0 ? 0.1 : -0.1);
  }
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights);
  EXPECT_EQ(result.corrected_transitions, 0);
  EXPECT_DOUBLE_EQ(result.offsets.back(), 0.0);
}

TEST(FloorHeightCorrection, ASubmapDuringTheRideGetsItsShare)
{
  Walk walk;
  walk.stay(0.0, 0.0);
  walk.odometry.emplace_back(0.0, 0.0, 0.0);
  walk.heights.push_back(2.0);
  walk.stay(0.0, 4.0);
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights);
  EXPECT_EQ(result.corrected_transitions, 1);
  EXPECT_NEAR(result.offsets[kStay], 2.0, 1e-9);
  EXPECT_NEAR(result.offsets.back(), 4.0, 1e-9);
}

TEST(FloorHeightCorrection, WithoutAHeightPerPoseNothingChanges)
{
  Walk walk;
  walk.stay(0.0, 0.0);
  walk.stay(0.0, 4.0);
  walk.heights.pop_back();
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights);
  EXPECT_EQ(result.corrected_transitions, 0);
  EXPECT_EQ(result.offsets, std::vector<double>(walk.odometry.size(), 0.0));
  EXPECT_TRUE(fhc::correctMissedFloorChanges({}, {}).offsets.empty());
}

// Adds the climb of an odometry that gains `rate` metres of height per metre travelled.
void addClimb(Walk & walk, double rate)
{
  double travel = 0.0;
  for (std::size_t i = 1; i < walk.odometry.size(); ++i) {
    travel += (walk.odometry[i] - walk.odometry[i - 1]).head<2>().norm();
    walk.odometry[i].z() += rate * travel;
  }
}

TEST(FloorHeightCorrection, TheClimbWithinAStayIsRemoved)
{
  Walk walk;
  walk.stay(0.0, 0.0);
  walk.stay(0.0, 4.0);
  walk.stay(0.0, 0.0);
  addClimb(walk, 0.01);
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights, {}, true);
  EXPECT_EQ(result.levelled_stays, 3);
  EXPECT_EQ(result.corrected_transitions, 2);
  for (std::size_t i = 0; i < walk.odometry.size(); ++i) {
    EXPECT_NEAR(walk.odometry[i].z() + result.offsets[i], walk.heights[i], 1e-9) << i;
  }
  EXPECT_EQ(fhc::correctMissedFloorChanges(walk.odometry, walk.heights).levelled_stays, 0);
}

TEST(FloorHeightCorrection, ARampKeepsItsHeight)
{
  // Up a 1 m ramp and back down: the same place has the same height, so nothing climbs.
  Walk walk;
  walk.stay(0.0, 0.0);
  for (std::size_t i = 0; i < walk.odometry.size(); ++i) {
    walk.odometry[i].z() = 0.05 * walk.odometry[i].x();
    walk.heights[i] = walk.odometry[i].z();
  }
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights, {}, true);
  for (const double offset : result.offsets) {
    EXPECT_NEAR(offset, 0.0, 1e-9);
  }
}

TEST(FloorHeightCorrection, WithoutRevisitsTheClimbStays)
{
  Walk walk;
  for (int i = 0; i < 100; ++i) {
    walk.odometry.emplace_back(i, 0.0, 0.01 * i);
    walk.heights.push_back(0.0);
  }
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights, {}, true);
  EXPECT_EQ(result.levelled_stays, 0);
  EXPECT_DOUBLE_EQ(result.offsets.back(), 0.0);
}

TEST(FloorHeightCorrection, PlacesTheHeightsTellApartAreNotTheSamePlace)
{
  // A walk back 1.6 m higher (a mezzanine, below the floor threshold) is no climb.
  Walk walk;
  walk.stay(0.0, 0.0);
  for (int i = 21; i < kStay; ++i) {
    walk.odometry[i].z() = 1.6;
    walk.heights[i] = 1.6;
  }
  const fhc::HeightCorrection result =
    fhc::correctMissedFloorChanges(walk.odometry, walk.heights, {}, true);
  EXPECT_EQ(result.levelled_stays, 0);
  EXPECT_DOUBLE_EQ(result.offsets.back(), 0.0);
}

struct Node
{
  Eigen::Isometry3d pose {Eigen::Isometry3d::Identity()};
};

TEST(FloorHeightCorrection, NodesKeepTheirOrientationAndHorizontalPosition)
{
  Walk walk;
  walk.stay(0.0, 0.0);
  walk.stay(0.0, 4.0);
  std::vector<Node> nodes(walk.odometry.size());
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    nodes[i].pose.translation() = walk.odometry[i];
    nodes[i].pose.linear() =
      Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitX()).toRotationMatrix();
  }
  const Eigen::Isometry3d before = nodes.back().pose;
  EXPECT_EQ(fhc::correctNodes(walk.heights, {}, nodes).corrected_transitions, 1);
  EXPECT_TRUE(nodes.back().pose.linear() == before.linear());
  EXPECT_NEAR(
    (nodes.back().pose.translation() - before.translation() - Eigen::Vector3d(0, 0, 4)).norm(),
    0.0, 1e-9);
}

TEST(FloorHeightCorrection, NodesWithoutAHeightYetKeepTheFloorBelowThem)
{
  Walk walk;
  walk.stay(0.0, 0.0);
  walk.stay(0.0, 4.0);
  std::vector<Node> nodes(walk.odometry.size());
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    nodes[i].pose.translation() = walk.odometry[i];
  }
  walk.heights.resize(walk.heights.size() - 3);
  EXPECT_EQ(fhc::correctNodes(walk.heights, {}, nodes).corrected_transitions, 1);
  EXPECT_NEAR(nodes.back().pose.translation().z(), 4.0, 1e-9);
  EXPECT_EQ(fhc::correctNodes({}, {}, nodes).corrected_transitions, 0);
}

}  // namespace
