// Copyright 2026 lidarslam_ros2 contributors.
// SPDX-License-Identifier: BSD-2-Clause
#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "graph_based_slam/walking_objects.hpp"

namespace
{

using graphslam::walking_objects::WalkingObjects;

// A box of points around (x, y) in the odometry frame, seen by a sensor 0.6 m above the floor.
void addBox(
  std::vector<Eigen::Vector3f> & points, const Eigen::Isometry3d & sensor, double x, double y,
  double size_x, double size_y)
{
  for (double dx = -size_x / 2; dx <= size_x / 2 + 1e-9; dx += 0.1) {
    for (double dy = -size_y / 2; dy <= size_y / 2 + 1e-9; dy += 0.1) {
      for (double z = 0.3; z < 1.7; z += 0.2) {
        points.push_back((sensor.inverse() * Eigen::Vector3d(x + dx, y + dy, z)).cast<float>());
      }
    }
  }
}

Eigen::Isometry3d sensorAt(double x, double yaw = 0.0)
{
  Eigen::Isometry3d sensor = Eigen::Isometry3d::Identity();
  sensor.translation() = Eigen::Vector3d(x, 0.0, 0.6);
  sensor.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return sensor;
}

struct Scene
{
  std::vector<Eigen::Vector3f> points;
  std::size_t person {0};  // the points before this one are the person's
};

// A robot at 1 m/s in a corridor, a pillar, and somebody whose place is given.
Scene scene(const Eigen::Isometry3d & sensor, double person_x, double person_y)
{
  Scene out;
  addBox(out.points, sensor, person_x, person_y, 0.4, 0.4);
  out.person = out.points.size();
  addBox(out.points, sensor, 8.0, 1.2, 0.4, 0.4);  // the pillar
  addBox(out.points, sensor, 5.0, 2.5, 20.0, 0.1);  // the walls
  addBox(out.points, sensor, 5.0, -2.5, 20.0, 0.1);
  return out;
}

TEST(WalkingObjects, FindsSomebodyWhoKeepsTheRobotsPaceAndNothingElse)
{
  WalkingObjects objects;
  for (int i = 0; i <= 40; ++i) {
    const double t = 0.1 * i;
    const Eigen::Isometry3d sensor = sensorAt(t, 0.3 * t);
    const Scene now = scene(sensor, t - 1.2, 0.1);
    const auto walking = objects.observe(t, sensor, now.points);
    if (i < 9) {
      EXPECT_TRUE(walking.empty()) << t;  // it takes a second to tell
    } else if (i > 12) {
      ASSERT_EQ(walking.size(), now.person) << t;
      EXPECT_EQ(walking.front(), 0U);
      EXPECT_EQ(walking.back(), now.person - 1);
    }
  }
}

TEST(WalkingObjects, KeepsFollowingSomebodyWhoStops)
{
  WalkingObjects objects;
  for (int i = 0; i <= 100; ++i) {
    const double t = 0.1 * i;
    const Scene now = scene(sensorAt(0.0), std::min(1.0 + t, 4.0), 0.0);
    const auto walking = objects.observe(t, sensorAt(0.0), now.points);
    if (i > 12) {
      EXPECT_EQ(walking.size(), now.person) << t;
    }
  }
}

TEST(WalkingObjects, LeavesStandingThingsAndLargeOnes)
{
  WalkingObjects objects;
  for (int i = 0; i <= 40; ++i) {
    const double t = 0.1 * i;
    const Eigen::Isometry3d sensor = sensorAt(t);
    Scene now = scene(sensor, 6.0, -0.5);  // somebody who stands
    addBox(now.points, sensor, 3.0 + t, 0.0, 2.5, 0.8);  // a cart that drives
    EXPECT_TRUE(objects.observe(t, sensor, now.points).empty()) << t;
  }
}

TEST(WalkingObjects, StartsAgainWhenTheClockGoesBack)
{
  WalkingObjects objects;
  for (const double start : {100.0, 5.0}) {
    for (int i = 0; i <= 20; ++i) {
      const double t = 0.1 * i;
      const Scene now = scene(sensorAt(0.0), 1.0 + t, 0.0);
      const auto walking = objects.observe(start + t, sensorAt(0.0), now.points);
      EXPECT_EQ(walking.empty(), i < 10) << start + t;
    }
  }
}

}  // namespace
