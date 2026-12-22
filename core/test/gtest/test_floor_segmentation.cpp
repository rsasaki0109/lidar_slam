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
#include <string>
#include <vector>

#include "graph_based_slam/floor_segmentation.hpp"

namespace
{

using graphslam::floor_segmentation::FloorSegmentationConfig;
using graphslam::floor_segmentation::TransitionType;
using graphslam::floor_segmentation::kTransitionFloor;
using graphslam::floor_segmentation::loopAllowed;
using graphslam::floor_segmentation::segmentFloors;

class TrajectoryBuilder
{
public:
  // Straight horizontal leg along +x (or -x) in steps of step_m.
  TrajectoryBuilder & walk(double distance_m, double step_m = 0.5, double dz_per_m = 0.0)
  {
    const int steps = static_cast<int>(std::abs(distance_m) / step_m + 0.5);
    const double sign = distance_m < 0.0 ? -1.0 : 1.0;
    for (int i = 0; i < steps; ++i) {
      position_.x() += sign * step_m;
      position_.z() += step_m * dz_per_m;
      positions_.push_back(position_);
    }
    return *this;
  }
  // Climb along +y with the given slope.
  TrajectoryBuilder & climb(double delta_z_m, double slope, double step_m = 0.3)
  {
    const double horizontal = std::abs(delta_z_m) / slope;
    const int steps = static_cast<int>(horizontal / step_m + 0.5);
    for (int i = 0; i < steps; ++i) {
      position_.y() += horizontal / steps;
      position_.z() += delta_z_m / steps;
      positions_.push_back(position_);
    }
    return *this;
  }
  // Vertical ride in place.
  TrajectoryBuilder & ride(double delta_z_m, int steps = 10)
  {
    for (int i = 0; i < steps; ++i) {
      position_.z() += delta_z_m / steps;
      positions_.push_back(position_);
    }
    return *this;
  }
  int size() const {return static_cast<int>(positions_.size());}
  const std::vector<Eigen::Vector3d> & positions() const {return positions_;}

private:
  Eigen::Vector3d position_{Eigen::Vector3d::Zero()};
  std::vector<Eigen::Vector3d> positions_{Eigen::Vector3d::Zero()};
};

TEST(FloorSegmentation, FlatTrajectoryIsOneLevel)
{
  TrajectoryBuilder t;
  t.walk(50.0).walk(-50.0);
  const auto seg = segmentFloors(t.positions());
  ASSERT_EQ(seg.levels.size(), 1U);
  EXPECT_TRUE(seg.transitions.empty());
  EXPECT_FALSE(seg.pending_transition);
  for (const int id : seg.floor_ids) {
    EXPECT_EQ(id, 0);
  }
}

TEST(FloorSegmentation, StairsOpenASecondLevelAndGateCrossFloorLoops)
{
  TrajectoryBuilder t;
  t.walk(20.0);
  const int ground_kf = t.size() - 1;
  t.climb(3.0, 0.7);
  const int first_upper = t.size();
  t.walk(-20.0);
  const int upper_kf = t.size() - 1;

  const FloorSegmentationConfig config;
  const auto seg = segmentFloors(t.positions(), config);
  ASSERT_EQ(seg.levels.size(), 2U);
  ASSERT_EQ(seg.transitions.size(), 1U);
  const auto & transition = seg.transitions[0];
  EXPECT_EQ(transition.type, TransitionType::STAIRS);
  EXPECT_EQ(transition.from_level, 0);
  EXPECT_EQ(transition.to_level, 1);
  EXPECT_NEAR(transition.delta_z_m, 3.0, 0.1);
  // The last stair step is already at the landing height.
  EXPECT_EQ(transition.kf_after, first_upper - 1);
  EXPECT_NEAR(seg.levels[1].height_m, 3.0, 1e-6);

  EXPECT_EQ(seg.floor_ids[ground_kf], 0);
  EXPECT_EQ(seg.floor_ids[upper_kf], 1);
  EXPECT_EQ(seg.floor_ids[first_upper - 2], kTransitionFloor);
  // Above each other in x/y-distance terms, different floors.
  EXPECT_FALSE(loopAllowed(seg, t.positions(), ground_kf - 30, upper_kf, config));
  EXPECT_TRUE(loopAllowed(seg, t.positions(), 0, ground_kf, config));
  EXPECT_TRUE(loopAllowed(seg, t.positions(), first_upper, upper_kf, config));
}

TEST(FloorSegmentation, ElevatorRideIsClassifiedAsElevator)
{
  TrajectoryBuilder t;
  t.walk(15.0).ride(4.0).walk(15.0);
  const auto seg = segmentFloors(t.positions());
  ASSERT_EQ(seg.transitions.size(), 1U);
  EXPECT_EQ(seg.transitions[0].type, TransitionType::ELEVATOR);
  EXPECT_NEAR(seg.transitions[0].horizontal_travel_m, 0.0, 1e-9);
}

TEST(FloorSegmentation, RampIsClassifiedAsRamp)
{
  TrajectoryBuilder t;
  t.walk(15.0).climb(3.0, 0.12).walk(15.0);
  const auto seg = segmentFloors(t.positions());
  ASSERT_EQ(seg.transitions.size(), 1U);
  EXPECT_EQ(seg.transitions[0].type, TransitionType::RAMP);
}

TEST(FloorSegmentation, ShortLandingIsNotALevel)
{
  TrajectoryBuilder t;
  // Half a storey, a 3 m landing, the second half.
  t.walk(15.0).climb(1.6, 0.7).walk(3.0).climb(1.6, 0.7).walk(15.0);
  const auto seg = segmentFloors(t.positions());
  ASSERT_EQ(seg.levels.size(), 2U);
  ASSERT_EQ(seg.transitions.size(), 1U);
  EXPECT_NEAR(seg.levels[1].height_m, 3.2, 0.05);
}

TEST(FloorSegmentation, ReturningDownJoinsTheKnownLevel)
{
  TrajectoryBuilder t;
  t.walk(20.0).climb(3.0, 0.7).walk(20.0).climb(-3.0, 0.7).walk(20.0);
  const auto seg = segmentFloors(t.positions());
  ASSERT_EQ(seg.levels.size(), 2U);
  ASSERT_EQ(seg.transitions.size(), 2U);
  EXPECT_EQ(seg.transitions[1].from_level, 1);
  EXPECT_EQ(seg.transitions[1].to_level, 0);
  EXPECT_EQ(seg.floor_ids.back(), 0);
  EXPECT_TRUE(loopAllowed(seg, t.positions(), 0, t.size() - 1));
}

// A barometer without a base station drifts with the weather: 0.5 m on each floor here, so the
// ground floor comes back 1.2 m higher on average, twice the level tolerance.
TEST(FloorSegmentation, ReturningAfterHeightDriftJoinsTheKnownLevel)
{
  TrajectoryBuilder t;
  t.walk(60.0, 0.5, 0.01).ride(3.9).walk(-60.0, 0.5, 0.01).ride(-3.9).walk(60.0, 0.5, 0.01);
  const auto seg = segmentFloors(t.positions());
  ASSERT_EQ(seg.levels.size(), 2U);
  ASSERT_EQ(seg.transitions.size(), 2U);
  EXPECT_EQ(seg.transitions[1].to_level, 0);
  EXPECT_EQ(seg.floor_ids.back(), 0);
}

// With the same drift, a third floor is still a new level and the way back finds each one.
TEST(FloorSegmentation, HeightDriftDoesNotMergeThreeFloors)
{
  TrajectoryBuilder t;
  t.walk(60.0, 0.5, 0.01).ride(3.0).walk(-60.0, 0.5, 0.01).ride(3.0).walk(60.0, 0.5, 0.01);
  t.ride(-3.0).walk(-60.0, 0.5, 0.01).ride(-3.0).walk(60.0, 0.5, 0.01);
  const auto seg = segmentFloors(t.positions());
  ASSERT_EQ(seg.levels.size(), 3U);
  ASSERT_EQ(seg.transitions.size(), 4U);
  EXPECT_EQ(seg.transitions[1].to_level, 2);
  EXPECT_EQ(seg.transitions[2].to_level, 1);
  EXPECT_EQ(seg.transitions[3].to_level, 0);
}

TEST(FloorSegmentation, ExcursionThatComesBackIsCancelled)
{
  TrajectoryBuilder t;
  // Up 2 m and straight back down without a plateau.
  t.walk(15.0).climb(2.0, 0.7).climb(-2.0, 0.7).walk(15.0);
  const auto seg = segmentFloors(t.positions());
  ASSERT_EQ(seg.levels.size(), 1U);
  EXPECT_TRUE(seg.transitions.empty());
  for (const int id : seg.floor_ids) {
    EXPECT_EQ(id, 0);
  }
}

TEST(FloorSegmentation, SlowZDriftIsNotAFloorChange)
{
  TrajectoryBuilder t;
  // 1 cm/m odometry drift over 400 m: 4 m of height, no floor.
  t.walk(400.0, 0.5, 0.01);
  const auto seg = segmentFloors(t.positions());
  EXPECT_EQ(seg.levels.size(), 1U);
  EXPECT_TRUE(seg.transitions.empty());
  EXPECT_GE(seg.drift_reanchor_count, 1);
}

TEST(FloorSegmentation, PendingClimbKeepsTransitionLabelsAndGatesByHeight)
{
  TrajectoryBuilder t;
  t.walk(15.0).climb(3.0, 0.7);
  const auto seg = segmentFloors(t.positions());
  EXPECT_TRUE(seg.pending_transition);
  EXPECT_EQ(seg.floor_ids.back(), kTransitionFloor);
  EXPECT_FALSE(loopAllowed(seg, t.positions(), 0, t.size() - 1));
}

TEST(FloorSegmentation, FloorHeightPriorWidensTheLevelMatch)
{
  // Odometry comes back 1.0 m below the ground floor (drift in the stairwell).
  TrajectoryBuilder t;
  t.walk(20.0).climb(3.0, 0.7).walk(20.0).climb(-4.0, 0.7).walk(20.0);
  FloorSegmentationConfig config;
  EXPECT_EQ(segmentFloors(t.positions(), config).levels.size(), 3U);
  config.floor_height_prior = 3.0;
  const auto seg = segmentFloors(t.positions(), config);
  EXPECT_EQ(seg.levels.size(), 2U);
  EXPECT_EQ(seg.floor_ids.back(), 0);
}

TEST(FloorSegmentation, DeterministicAndReportIsStable)
{
  TrajectoryBuilder t;
  t.walk(20.0).climb(3.0, 0.7).walk(20.0);
  const auto a = segmentFloors(t.positions());
  const auto b = segmentFloors(t.positions());
  EXPECT_EQ(a.floor_ids, b.floor_ids);
  const std::string report = graphslam::floor_segmentation::formatFloorReportYaml(a);
  EXPECT_EQ(report, graphslam::floor_segmentation::formatFloorReportYaml(b));
  EXPECT_NE(report.find("type: stairs"), std::string::npos);
  EXPECT_NE(report.find("levels:\n  - {id: 0"), std::string::npos);
}

TEST(FloorSegmentation, LevelsAtTheSameHeightNowMayCloseLoops)
{
  // Height drift along a flat floor can read as a ramp and split it into two levels; keyframes
  // of the two levels that sit at the same height now are not on different storeys.
  graphslam::floor_segmentation::FloorSegmentation seg;
  seg.floor_ids = {0, 1, 1};
  const std::vector<Eigen::Vector3d> positions = {
    Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(1.0, 0.0, 0.1), Eigen::Vector3d(0.0, 0.0, 3.0)};
  const FloorSegmentationConfig config;  // level tolerance 0.4 x 1.5 m = 0.6 m
  EXPECT_TRUE(loopAllowed(seg, positions, 0, 1, config));
  EXPECT_FALSE(loopAllowed(seg, positions, 0, 2, config));
}

TEST(FloorSegmentation, EmptyAndOutOfRangeInputs)
{
  const std::vector<Eigen::Vector3d> empty;
  const auto seg = segmentFloors(empty);
  EXPECT_TRUE(seg.floor_ids.empty());
  EXPECT_TRUE(seg.levels.empty());
  EXPECT_TRUE(loopAllowed(seg, empty, 0, 1));
}

}  // namespace
