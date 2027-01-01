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
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "graph_based_slam/hand_added_loop.hpp"
#include "graph_based_slam/low_overlap_loop.hpp"

namespace hand = graphslam::hand_added_loop;
namespace lo = graphslam::low_overlap_loop;

namespace
{

struct Box
{
  Eigen::Vector3d low, high;
};

// A scan of axis-aligned boxes and a floor by a regular fan of rays, sensor 1 m above the floor.
lo::Scan scanOf(const std::vector<Box> & boxes, double x, double y, double yaw)
{
  lo::Scan scan;
  scan.pose = Eigen::Translation3d(x, y, 1.0) * Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ());
  const Eigen::Vector3d origin = scan.pose.translation();
  for (int i = 0; i < 360; ++i) {
    for (int j = -10; j <= 30; ++j) {
      const double azimuth = i * M_PI / 180.0, elevation = j * 1.3 * M_PI / 180.0;
      const Eigen::Vector3d local(std::cos(elevation) * std::cos(azimuth),
        std::cos(elevation) * std::sin(azimuth), std::sin(elevation));
      const Eigen::Vector3d ray = scan.pose.linear() * local;
      double range = ray.z() < -1e-9 ? -origin.z() / ray.z() : 1e9;
      for (const Box & box : boxes) {
        double near = -1e9, far = 1e9;
        for (int k = 0; k < 3; ++k) {
          const double d = std::abs(ray(k)) < 1e-12 ? 1e-12 : ray(k);
          const double a = (box.low(k) - origin(k)) / d, b = (box.high(k) - origin(k)) / d;
          near = std::max(near, std::min(a, b));
          far = std::min(far, std::max(a, b));
        }
        if (near <= far && near > 0.0) {
          range = std::min(range, near);
        }
      }
      if (range < 40.0) {
        scan.points.push_back((local * range).cast<float>());
      }
    }
  }
  return scan;
}

Box wall(double x0, double y0, double x1, double y1)
{
  return {{x0, y0, 0.0}, {x1, y1, 3.0}};
}

// Two corridors that cross at the origin, 2.4 m wide, with a door recess at different places.
std::vector<Box> crossing()
{
  return {wall(1.2, 1.2, 4.0, 1.4), wall(4.0, 1.5, 5.0, 1.7), wall(5.0, 1.2, 12.0, 1.4),
    wall(1.2, -1.4, 12.0, -1.2), wall(-9.0, -1.4, -1.2, -1.2), wall(-9.0, 1.2, -1.2, 1.4),
    wall(1.2, 1.4, 1.4, 5.5), wall(1.5, 5.5, 1.7, 6.5), wall(1.2, 6.5, 1.4, 12.0),
    wall(-1.4, 1.4, -1.2, 12.0), wall(-1.4, -9.0, -1.2, -1.4), wall(1.2, -9.0, 1.4, -1.4),
    wall(-9.2, -1.4, -9.0, 1.4), wall(-1.4, -9.2, 1.4, -9.0)};
}

std::vector<lo::Scan> moved(std::vector<lo::Scan> scans, const Eigen::Isometry3d & by)
{
  for (auto & scan : scans) {
    scan.pose = by * scan.pose;
  }
  return scans;
}

}  // namespace

TEST(LowOverlapLoop, ClosesTwoCorridorsThatShareAJunction)
{
  const auto world = crossing();
  const std::vector<lo::Scan> target {
    scanOf(world, 3.0, 0.0, 0.0), scanOf(world, 4.5, 0.0, 0.0), scanOf(world, 6.0, 0.0, 0.0)};
  const std::vector<lo::Scan> source {
    scanOf(world, 0.0, 3.0, -M_PI / 2), scanOf(world, 0.0, 4.5, -M_PI / 2),
    scanOf(world, 0.0, 6.0, -M_PI / 2)};
  const Eigen::Vector3d at = source.front().pose.translation();
  const Eigen::Isometry3d drift = Eigen::Translation3d(at + Eigen::Vector3d(1.3, -0.8, 0.0)) *
    Eigen::AngleAxisd(0.07, Eigen::Vector3d::UnitZ()) * Eigen::Translation3d(-at);

  const lo::Result result = lo::closeLoop(moved(source, drift), target, 80.0, lo::Config());

  ASSERT_TRUE(result.accepted()) << lo::verdictName(result.verdict) << " " << result.matched;
  const Eigen::Isometry3d error = result.correction * drift;
  EXPECT_LT((error * at - at).norm(), 0.1);
  EXPECT_LT(Eigen::AngleAxisd(error.linear()).angle(), 0.02);
}

TEST(LowOverlapLoop, RefusesAShiftTheOdometryCannotHaveDrifted)
{
  // The same views, but only 5 m of travel for a 1.3 m shift.
  const auto world = crossing();
  const std::vector<lo::Scan> target {scanOf(world, 3.0, 0.0, 0.0), scanOf(world, 4.5, 0.0, 0.0)};
  const std::vector<lo::Scan> source {
    scanOf(world, 0.0, 3.0, 0.0), scanOf(world, 0.0, 4.5, 0.0)};
  const Eigen::Isometry3d drift(Eigen::Translation3d(1.3, 0.0, 0.0));
  EXPECT_FALSE(lo::closeLoop(moved(source, drift), target, 5.0, lo::Config()).accepted());
}

TEST(LowOverlapLoop, RefusesAPlainCorridor)
{
  // Nothing fixes the position along it.
  const std::vector<Box> world {wall(-60.0, 1.2, 60.0, 1.4), wall(-60.0, -1.4, 60.0, -1.2)};
  const std::vector<lo::Scan> target {scanOf(world, 0.0, 0.0, 0.0), scanOf(world, 1.5, 0.0, 0.0)};
  const std::vector<lo::Scan> source {scanOf(world, 5.0, 0.0, 0.0), scanOf(world, 6.5, 0.0, 0.0)};
  EXPECT_FALSE(lo::closeLoop(source, target, 80.0, lo::Config()).accepted());
}

TEST(LowOverlapLoop, RefusesAnotherRoom)
{
  // A closed room of the corridor's width: parts of its walls match, others stand where the
  // other view looked through.
  const std::vector<Box> room {wall(-2.5, 1.2, 2.5, 1.4), wall(-2.5, -1.4, 2.5, -1.2),
    wall(-2.7, -1.4, -2.5, 1.4), wall(2.5, -1.4, 2.7, 1.4)};
  const std::vector<lo::Scan> target {
    scanOf(crossing(), 0.5, 0.0, 0.0), scanOf(crossing(), -1.0, 0.0, 0.0)};
  const std::vector<lo::Scan> source {scanOf(room, 0.5, 0.0, 0.0), scanOf(room, -1.0, 0.0, 0.0)};
  const lo::Result result = lo::closeLoop(source, target, 80.0, lo::Config());
  EXPECT_EQ(result.verdict, lo::Verdict::CONTRADICTED) << lo::verdictName(result.verdict);
}

TEST(LowOverlapLoop, EmptyInputClosesNothing)
{
  EXPECT_FALSE(lo::closeLoop({}, {}, 80.0, lo::Config()).accepted());
  EXPECT_FALSE(lo::closeLoop({lo::Scan()}, {lo::Scan()}, 80.0, lo::Config()).accepted());
}

namespace
{

std::vector<lo::Scan> viewsEast(const std::vector<Box> & world)
{
  return {scanOf(world, 3.0, 0.0, 0.0), scanOf(world, 4.5, 0.0, 0.0), scanOf(world, 6.0, 0.0, 0.0)};
}

std::vector<lo::Scan> viewsNorth(const std::vector<Box> & world)
{
  return {scanOf(world, 0.0, 3.0, -M_PI / 2), scanOf(world, 0.0, 4.5, -M_PI / 2),
    scanOf(world, 0.0, 6.0, -M_PI / 2)};
}

std::string writeCsv(const std::string & rows)
{
  const std::string path = ::testing::TempDir() + "added_loop_edges.csv";
  std::ofstream(path) << hand::csvHeader() << "\n" << rows;
  return path;
}

}  // namespace

TEST(HandAddedLoop, RegistersAroundTheGuessWhereverTheOdometryPutTheViews)
{
  const auto world = crossing();
  const auto from = viewsEast(world);
  const auto to = viewsNorth(world);
  const Eigen::Isometry3d truth = from.front().pose.inverse() * to.front().pose;
  // The odometry is 30 m and 1.2 m of height off; the person's guess 1.4 m, 0.9 m and 5 deg.
  Eigen::Isometry3d drift = Eigen::Isometry3d::Identity();
  drift.translation() = Eigen::Vector3d(30.0, -5.0, 1.2);
  hand::Request request;
  request.from = 3;
  request.to = 90;
  request.search_radius_m = 3.0;
  request.relative_pose = truth * Eigen::Translation3d(1.0, -1.0, 0.9) *
    Eigen::AngleAxisd(0.09, Eigen::Vector3d::UnitZ());

  const hand::Result result =
    hand::registerViews(from, moved(to, drift), request, hand::Config());

  ASSERT_TRUE(result.registration.accepted()) <<
    lo::verdictName(result.registration.verdict) << " " << result.registration.matched;
  const Eigen::Isometry3d error = truth.inverse() * result.relative_pose;
  EXPECT_LT(error.translation().norm(), 0.1);
  EXPECT_LT(Eigen::AngleAxisd(error.linear()).angle(), 0.02);
}

TEST(HandAddedLoop, RefusesViewsOfDifferentPlaces)
{
  // A room with other proportions, said to be the crossing.
  const std::vector<Box> room {wall(-6.0, -4.0, 6.0, -3.8), wall(-6.0, 3.8, 6.0, 4.0),
    wall(-6.2, -4.0, -6.0, 4.0), wall(6.0, -4.0, 6.2, 4.0)};
  hand::Request request;
  request.from = 3;
  request.to = 90;
  request.search_radius_m = 2.0;
  const hand::Result result = hand::registerViews(
    viewsEast(crossing()), {scanOf(room, 0.0, 0.0, 0.0)}, request, hand::Config());
  EXPECT_FALSE(result.registration.accepted());
  EXPECT_FALSE(hand::advice(result.registration.verdict).empty());
}

TEST(HandAddedLoop, KeepsTheTwoSidesApart)
{
  hand::Request request;
  request.from = 10;
  request.to = 14;
  EXPECT_EQ(hand::sideWindow(request, 3), 1);
  request.to = 11;
  EXPECT_EQ(hand::sideWindow(request, 3), 0);
  request.to = 100;
  EXPECT_EQ(hand::sideWindow(request, 3), 3);
}

TEST(HandAddedLoop, ReadsTheCsvAndNamesTheWrongLine)
{
  const auto requests = hand::load(writeCsv("7,2,1.5,1,2,3,0,0,0,2\n\n1,4,0,0,0,0,0,0,0,1\n"), 8);
  ASSERT_EQ(requests.size(), 2U);
  EXPECT_EQ(requests[0].from, 2);  // put in order, with the inverse pose
  EXPECT_EQ(requests[0].to, 7);
  EXPECT_TRUE(requests[0].relative_pose.translation().isApprox(Eigen::Vector3d(-1, -2, -3)));
  EXPECT_DOUBLE_EQ(requests[1].search_radius_m, 0.0);

  for (const std::string bad : {
      "1,8,1,0,0,0,0,0,0,1", "3,3,1,0,0,0,0,0,0,1", "-1,3,1,0,0,0,0,0,0,1",
      "1,3,99,0,0,0,0,0,0,1", "1,3,1,0,0,0,0,0,0,0", "1,3,1,0,0,0,0,0,0", "1,3,1,x,0,0,0,0,0,1",
      "1,3,1,nan,0,0,0,0,0,1", "0,1,1,0,0,0,0,0,0,1\n1,0,1,0,0,0,0,0,0,1"})
  {
    try {
      hand::load(writeCsv(bad + "\n"), 8);
      FAIL() << bad;
    } catch (const std::runtime_error & error) {
      EXPECT_NE(std::string(error.what()).find("line "), std::string::npos);
    }
  }
  EXPECT_THROW(hand::load("/nonexistent.csv", 8), std::runtime_error);
}
