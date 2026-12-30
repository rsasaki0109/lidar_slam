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

#include <pcl/common/transforms.h>

#include <cmath>

#include "graph_based_slam/coarse_alignment.hpp"

namespace graphslam
{
namespace
{

using Cloud = pcl::PointCloud<pcl::PointXYZI>;

void addWall(Cloud & cloud, double x0, double y0, double x1, double y1, double height)
{
  const double length = std::hypot(x1 - x0, y1 - y0);
  for (double s = 0.0; s <= length; s += 0.3) {
    for (double z = -1.8; z <= height; z += 0.4) {
      pcl::PointXYZI point;
      point.x = static_cast<float>(x0 + (x1 - x0) * s / length);
      point.y = static_cast<float>(y0 + (y1 - y0) * s / length);
      point.z = static_cast<float>(z);
      cloud.push_back(point);
    }
  }
}

void addGround(Cloud & cloud)
{
  for (double x = -50.0; x <= 50.0; x += 1.0) {
    for (double y = -50.0; y <= 50.0; y += 1.0) {
      pcl::PointXYZI point;
      point.x = static_cast<float>(x);
      point.y = static_cast<float>(y);
      point.z = -1.8F;
      cloud.push_back(point);
    }
  }
}

// A crossing with houses of different sizes.
Cloud crossing()
{
  Cloud cloud;
  addGround(cloud);
  addWall(cloud, 8.0, 7.0, 31.0, 7.0, 6.0);
  addWall(cloud, 8.0, 7.0, 8.0, 40.0, 6.0);
  addWall(cloud, -9.0, 10.0, -26.0, 10.0, 8.0);
  addWall(cloud, -9.0, 10.0, -9.0, 22.0, 8.0);
  addWall(cloud, 12.0, -8.0, 44.0, -8.0, 5.0);
  addWall(cloud, 12.0, -8.0, 12.0, -19.0, 5.0);
  addWall(cloud, -7.0, -11.0, -33.0, -11.0, 7.0);
  return cloud;
}

// Seen from a pose that is off by this.
Cloud moved(const Cloud & cloud, const Eigen::Isometry3d & error)
{
  Cloud result;
  pcl::transformPointCloud(cloud, result, error.matrix().cast<float>());
  return result;
}

Eigen::Isometry3d poseError(double x, double y, double z, double yaw_deg)
{
  return Eigen::Translation3d(x, y, z) *
         Eigen::AngleAxisd(yaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ());
}

TEST(CoarseAlignment, FindsAPlaceThatIsManyMetresOff)
{
  const Cloud target = crossing();
  for (const Eigen::Isometry3d & error : {
      poseError(9.0, -7.0, 1.5, 2.0), poseError(-14.0, 11.0, -2.0, -3.0),
      poseError(0.0, 0.0, 0.0, 0.0)})
  {
    const coarse_alignment::Result result = coarse_alignment::align(
      moved(target, error), error.translation(), target, Eigen::Vector3d::Zero());
    ASSERT_TRUE(result.found) << result.score << " " << result.second_ratio;
    const Eigen::Matrix4d left = result.correction.cast<double>() * error.matrix();
    EXPECT_LT((left.block<3, 1>(0, 3).norm()), 1.5);
    EXPECT_GT(left(0, 0), std::cos(1.1 * M_PI / 180.0));
  }
}

TEST(CoarseAlignment, GivesNoAnswerWhereSeveralShiftsFit)
{
  // Between two long walls nothing tells how far along the street the robot is.
  Cloud street;
  addGround(street);
  addWall(street, -100.0, 8.0, 100.0, 8.0, 6.0);
  addWall(street, -100.0, -8.0, 100.0, -8.0, 6.0);
  const Eigen::Isometry3d error = poseError(6.0, 3.0, 0.0, 0.0);
  const coarse_alignment::Result along = coarse_alignment::align(
    moved(street, error), error.translation(), street, Eigen::Vector3d::Zero());
  EXPECT_FALSE(along.found);
  EXPECT_GT(along.second_ratio, 0.8);
}

TEST(CoarseAlignment, GivesNoAnswerForAnotherPlaceOrAnOpenField)
{
  Cloud other;
  addGround(other);
  addWall(other, -40.0, 15.0, 20.0, 35.0, 6.0);
  addWall(other, 15.0, -30.0, 25.0, 20.0, 6.0);
  EXPECT_FALSE(
    coarse_alignment::align(
      other, Eigen::Vector3d::Zero(), crossing(), Eigen::Vector3d::Zero()).found);
  Cloud field;
  addGround(field);
  EXPECT_FALSE(
    coarse_alignment::align(
      field, Eigen::Vector3d::Zero(), crossing(), Eigen::Vector3d::Zero()).found);
  EXPECT_FALSE(
    coarse_alignment::align(
      Cloud(), Eigen::Vector3d::Zero(), Cloud(), Eigen::Vector3d::Zero()).found);
}

TEST(UprightOverlap, TellsAPlaceFromAnotherOnTheSameGround)
{
  const Cloud target = crossing();
  const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  EXPECT_NEAR(coarse_alignment::uprightOverlap(target, origin, target), 1.0, 1e-9);
  // What a registration leaves.
  EXPECT_GT(
    coarse_alignment::uprightOverlap(
      moved(target, poseError(0.1, 0.1, 0.05, 0.0)), origin, target), 0.8);
  // Half a metre moves these thin walls, which stand on the edge of a cell, to the next cell:
  // it counts half, so the share falls but not to that of another place.
  const double half_a_metre = coarse_alignment::uprightOverlap(
    moved(target, poseError(0.4, -0.3, 0.1, 0.3)), origin, target);
  EXPECT_GT(half_a_metre, 0.6);
  EXPECT_LT(half_a_metre, 0.8);
  // Registered a few metres off, and another place.
  EXPECT_LT(
    coarse_alignment::uprightOverlap(
      moved(target, poseError(3.0, 4.0, 0.0, 0.0)), origin, target), 0.5);
  Cloud other;
  addGround(other);
  addWall(other, -40.0, 15.0, 20.0, 35.0, 6.0);
  addWall(other, 15.0, -30.0, 25.0, 20.0, 6.0);
  EXPECT_LT(coarse_alignment::uprightOverlap(other, origin, target), 0.5);
}

TEST(UprightOverlap, DoesNotJudgeAnOpenField)
{
  Cloud field;
  addGround(field);
  EXPECT_TRUE(
    std::isnan(coarse_alignment::uprightOverlap(field, Eigen::Vector3d::Zero(), crossing())));
  EXPECT_TRUE(
    std::isnan(coarse_alignment::uprightOverlap(Cloud(), Eigen::Vector3d::Zero(), Cloud())));
}

TEST(CoarseAlignment, DoesNotLookBeyondTheSearchRange)
{
  const Cloud target = crossing();
  const Eigen::Isometry3d error = poseError(9.0, -7.0, 0.0, 0.0);
  coarse_alignment::Config config;
  config.search_range_m = 5.0;
  EXPECT_FALSE(
    coarse_alignment::align(
      moved(target, error), error.translation(), target, Eigen::Vector3d::Zero(), config).found);
}

}  // namespace
}  // namespace graphslam
