// Copyright 2026 lidarslam_ros2 contributors. BSD-2-Clause.

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <string>
#include <vector>

#include "lidarslam_core/lidar_only_odometry.hpp"

using lidarslam_core::estimate_scan_motion;
using lidarslam_core::ScanMotion;
using lidarslam_core::ScanMotionOptions;
using lidarslam_core::TimedPoints;

namespace
{

// Points on the walls, floor and ceiling of an 8 x 6 x 3 m room and on a box in it.
std::vector<Eigen::Vector3d> room(const std::size_t count, const unsigned seed)
{
  std::mt19937 random(seed);
  std::uniform_real_distribution<double> unit(-1.0, 1.0);
  std::vector<Eigen::Vector3d> points;
  while (points.size() < count) {
    const bool box = points.size() % 5 == 0;
    const Eigen::Vector3d half = box ? Eigen::Vector3d(0.5, 0.8, 1.0) : Eigen::Vector3d(4, 3, 1.5);
    Eigen::Vector3d point(unit(random), unit(random), unit(random));
    const int axis = static_cast<int>(random() % 3);
    point[axis] = point[axis] < 0.0 ? -1.0 : 1.0;
    const Eigen::Vector3d center = box ? Eigen::Vector3d(2, 1, -0.5) : Eigen::Vector3d(0, 0, 0);
    points.push_back(point.cwiseProduct(half) + center);
  }
  return points;
}

rko_lio::core::VoxelHashMap room_map()
{
  rko_lio::core::VoxelHashMap map(0.5, 100.0, 20);
  map.add_points(room(60000, 1));
  return map;
}

// The room as a sensor sees it that moves by `twist` from `previous` during the scan.
TimedPoints moving_scan(
  const Sophus::SE3d & previous, const ScanMotion::Tangent & twist, const std::size_t count)
{
  TimedPoints scan;
  scan.points = room(count, 2);
  for (std::size_t i = 0; i < count; ++i) {
    // Not in the points' order, which goes with the surfaces.
    const double fraction = static_cast<double>(i * 7919 % count) / static_cast<double>(count);
    scan.fractions.push_back(fraction);
    scan.points[i] = (previous * Sophus::SE3d::exp(fraction * twist)).inverse() * scan.points[i];
  }
  return scan;
}

ScanMotion::Tangent tangent(double x, double y, double z, double rx, double ry, double rz)
{
  ScanMotion::Tangent result;
  result << x, y, z, rx, ry, rz;
  return result;
}

}  // namespace

TEST(LidarOnlyOdometry, FindsTheMotionDuringTheScan)
{
  const auto map = room_map();
  const Sophus::SE3d previous(Sophus::SO3d::rotZ(0.4), Eigen::Vector3d(-1.0, 0.5, 0.1));
  const auto twist = tangent(0.15, -0.05, 0.02, 0.02, -0.03, 0.12);
  const auto scan = moving_scan(previous, twist, 1500);
  const auto predicted = tangent(0.1, 0, 0, 0, 0, 0.05);
  const ScanMotion motion = estimate_scan_motion(map, previous, scan, predicted, ScanMotionOptions{});
  ASSERT_TRUE(motion.valid);
  const Sophus::SE3d error = (previous * Sophus::SE3d::exp(twist)).inverse() * motion.end;
  EXPECT_LT(error.translation().norm(), 0.01);
  EXPECT_LT(error.so3().log().norm(), 0.003);
  EXPECT_LT((motion.twist - twist).head<3>().norm(), 0.03);
  EXPECT_LT((motion.twist - twist).tail<3>().norm(), 0.01);
  // The translation block averages n n^T over unit normals in all directions.
  EXPECT_NEAR((motion.information.topLeftCorner<3, 3>().trace()), 1.0, 1e-9);
  EXPECT_GT(motion.information.diagonal().minCoeff(), 0.1);
  EXPECT_GT(motion.agreement, 0.6);  // not 1: no single plane at the edges
}

TEST(LidarOnlyOdometry, NormalsAreThoseOfTheMap)
{
  for (const bool compact : {false, true}) {
    rko_lio::core::VoxelHashMap map(0.5, 100.0, 20);
    map.set_compact_points(compact);
    auto points = room(4000, 3);
    // Some exactly as far from each other as others: the order decides which ones count.
    for (std::size_t i = 0; i < points.size(); i += 2) {
      points[i] = (points[i] * 8.0).array().round() / 8.0;
    }
    map.add_points(points);
    std::size_t with_normal = 0;
    for (const Eigen::Vector3d & point : map.pointcloud()) {
      const auto expected = map.local_normal(point);
      const auto found = lidarslam_core::surface_normal(map, point);
      ASSERT_EQ(found.has_value(), expected.has_value());
      if (expected) {
        ASSERT_EQ(*found, *expected);
        ++with_normal;
      }
    }
    EXPECT_GT(with_normal, 500u);
  }
}

TEST(LidarOnlyOdometry, GivesNoMotionWithoutEnoughMatches)
{
  const auto map = room_map();
  TimedPoints away = moving_scan(Sophus::SE3d(), ScanMotion::Tangent::Zero(), 500);
  for (Eigen::Vector3d & point : away.points) {point.x() += 40.0;}
  EXPECT_FALSE(
    estimate_scan_motion(map, Sophus::SE3d(), away, ScanMotion::Tangent::Zero(), {}).valid);
  EXPECT_FALSE(
    estimate_scan_motion(map, Sophus::SE3d(), {}, ScanMotion::Tangent::Zero(), {}).valid);
}

TEST(LidarOnlyOdometry, TurnsOffWhatNeedsAnImu)
{
  rko_lio::driver::DriverConfig config;
  config.lio.initialization_phase = true;
  config.lio.gyro_bias_time_constant_sec = 5.0;
  config.lio.voxel_size = 0.25;
  const std::vector<std::string> changed = lidarslam_core::use_without_imu(config);
  const std::vector<std::string> expected{"initialization_phase", "gyro_bias_time_constant_sec"};
  EXPECT_EQ(changed, expected);
  EXPECT_FALSE(config.lio.initialization_phase);
  EXPECT_EQ(config.lio.gyro_bias_time_constant_sec, 0.0);
  EXPECT_EQ(config.lio.voxel_size, 0.25);
  EXPECT_TRUE(config.extrinsic_imu2base.set);
  EXPECT_TRUE(lidarslam_core::use_without_imu(config).empty());
}
