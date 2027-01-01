// Copyright 2027 Sasaki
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

#include <random>
#include <vector>

#include "graph_based_slam/keyframe_icp_loop.hpp"

namespace ki = graphslam::keyframe_icp_loop;

namespace
{

// A street corner far from the origin: floor, two walls at a right angle and three posts. Points at
// random places: two regular grids would lock into each other.
ki::Points corner(double length)
{
  const Eigen::Vector3d at(800.0, -1200.0, 30.0);
  std::mt19937 random(1);
  const auto draw = [&](double size) {return size * random() / 4294967296.0;};
  ki::Points points;
  for (int i = 0; i < static_cast<int>(1500.0 * length); ++i) {
    const double u = draw(length);
    const double v = draw(3.0);
    points.push_back(at + Eigen::Vector3d(u, 0.0, v));
    points.push_back(at + Eigen::Vector3d(0.0, u, v));
    points.push_back(at + Eigen::Vector3d(u, v, 0.0));
  }
  for (const double x : {2.0, 5.0, 7.5}) {
    for (double v = 0.05; v < 3.0; v += 0.05) {
      points.push_back(at + Eigen::Vector3d(x, 2.0 + 0.3 * x, v));
    }
  }
  return points;
}

ki::Points moved(const ki::Points & points, const Eigen::Isometry3d & by)
{
  ki::Points out;
  for (const auto & p : points) {
    out.push_back(by * p);
  }
  return out;
}

Eigen::Isometry3d shift(double x, double y, double yaw)
{
  const Eigen::Vector3d at(803.0, -1197.0, 31.0);
  return Eigen::Translation3d(at + Eigen::Vector3d(x, y, 0.1)) *
         Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::Translation3d(-at);
}

}  // namespace

TEST(KeyframeIcpLoop, PutsTheKeyframeBackOntoTheMap)
{
  // Single points, metres apart, so that only one pose fits. On plain walls the points also hold
  // on to their neighbours along the wall, and about 0.1 m can be left.
  const Eigen::Vector3d at(803.0, -1197.0, 31.0);
  std::mt19937 random(1);
  const auto draw = [&](double size) {return size * (random() / 4294967296.0 - 0.5);};
  ki::Points map;
  for (int i = 0; i < 300; ++i) {
    const double x = draw(40.0);
    const double y = draw(40.0);
    map.push_back(at + Eigen::Vector3d(x, y, draw(10.0)));
  }
  const Eigen::Isometry3d drift = shift(0.5, -0.4, 0.02);
  const ki::Result result = ki::closeLoop(
    moved(ki::Points(map.begin(), map.begin() + 150), drift), map);
  ASSERT_TRUE(result.accepted) << result.fitness;
  const Eigen::Isometry3d left = result.correction * drift;
  EXPECT_LT((left * at - at).norm(), 0.01);
  EXPECT_LT(Eigen::AngleAxisd(left.linear()).angle(), 0.001);
  EXPECT_GT(result.iterations, 1);
}

TEST(KeyframeIcpLoop, TheFitnessCountsThePointsTheMapDoesNotHave)
{
  // The same corner, but the keyframe saw 20 m more of the street than the map has.
  const ki::Result result = ki::closeLoop(corner(28.0), corner(8.0));
  EXPECT_GT(result.fitness, 0.3);
  EXPECT_FALSE(result.accepted);
  ki::Config open;
  open.max_fitness = 1e9;
  EXPECT_TRUE(ki::closeLoop(corner(28.0), corner(8.0), open).accepted);
}

TEST(KeyframeIcpLoop, RepeatsExactly)
{
  const ki::Points keyframe = moved(corner(8.0), shift(0.5, -0.4, 0.05));
  const ki::Result a = ki::closeLoop(keyframe, corner(12.0));
  const ki::Result b = ki::closeLoop(keyframe, corner(12.0));
  EXPECT_EQ(a.fitness, b.fitness);
  EXPECT_TRUE(a.correction.matrix() == b.correction.matrix());
}

TEST(KeyframeIcpLoop, EmptyOrFarAwayCloudsCloseNothing)
{
  EXPECT_FALSE(ki::closeLoop({}, corner(8.0)).accepted);
  EXPECT_FALSE(ki::closeLoop(corner(8.0), {}).accepted);
  const Eigen::Isometry3d far(Eigen::Translation3d(100.0, 0.0, 0.0));
  EXPECT_FALSE(ki::closeLoop(moved(corner(8.0), far), corner(8.0)).accepted);
}

TEST(KeyframeIcpLoop, OneMeanPointPerVoxel)
{
  const ki::Points means = ki::voxelMeans(
    {{0.05, 0.05, 0.05}, {0.15, 0.05, 0.05}, {-0.05, 0.05, 0.05}}, 0.2);
  ASSERT_EQ(means.size(), 2U);
  EXPECT_NEAR(means[0].x(), -0.05, 1e-12);
  EXPECT_NEAR(means[1].x(), 0.10, 1e-12);
}
