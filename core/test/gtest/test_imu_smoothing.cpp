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
#include <cstddef>
#include <random>
#include <string>
#include <vector>

#include "graph_based_slam/imu_smoothing.hpp"

namespace
{

using graphslam::imu_smoothing::Config;
using graphslam::imu_smoothing::ImuSample;
using graphslam::imu_smoothing::Result;
using graphslam::imu_smoothing::StampedPose;
using graphslam::imu_smoothing::smooth;

// Seconds since the epoch, where a double resolves 0.2 microseconds.
constexpr double kStart = 1.7e9;
constexpr double kDuration = 200.0;
const Eigen::Vector3d kAccelBias(0.10, -0.06, 0.08);
const Eigen::Vector3d kGyroBias(0.004, -0.002, 0.001);

// Walking a loop with a stride: the body in a level world.
Eigen::Isometry3d truth(double t)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() << 20.0 * std::sin(0.06 * t), 15.0 * std::sin(0.11 * t),
    0.03 * std::sin(9.0 * t);
  pose.linear() = (Eigen::AngleAxisd(0.4 * std::sin(0.2 * t), Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(0.05 * std::sin(4.0 * t), Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(0.04 * std::sin(3.0 * t), Eigen::Vector3d::UnitX())).toRotationMatrix();
  return pose;
}

Eigen::Isometry3d bodyFromImu()
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = (Eigen::AngleAxisd(2.0, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())).toRotationMatrix();
  pose.translation() << 0.1, -0.05, 0.2;
  return pose;
}

// What the IMU reads on the way: by differences of the true motion.
std::vector<ImuSample> imuSamples(double accel_unit = 1.0)
{
  std::mt19937 random(7);
  std::normal_distribution<double> noise(0.0, 1.0);
  const auto noisy = [&](double sigma) {
      const double x = noise(random);
      const double y = noise(random);
      return Eigen::Vector3d(sigma * x, sigma * y, sigma * noise(random));
    };
  std::vector<ImuSample> samples;
  const double h = 1.0e-3;
  for (int i = -4; i < static_cast<int>(kDuration * 200.0) + 4; ++i) {
    const double t = i / 200.0;
    const Eigen::Isometry3d now = truth(t) * bodyFromImu();
    const Eigen::Isometry3d before = truth(t - h) * bodyFromImu();
    const Eigen::Isometry3d after = truth(t + h) * bodyFromImu();
    ImuSample sample;
    sample.stamp_sec = kStart + t;
    const Eigen::AngleAxisd turn(before.linear().transpose() * after.linear());
    sample.gyro = turn.angle() * turn.axis() / (2.0 * h) + kGyroBias + noisy(0.01);
    const Eigen::Vector3d accel =
      (after.translation() - 2.0 * now.translation() + before.translation()) / (h * h);
    sample.accel = now.linear().transpose() * (accel + Eigen::Vector3d(0.0, 0.0, 9.81)) +
      kAccelBias + noisy(0.1);
    sample.accel /= accel_unit;
    samples.push_back(sample);
  }
  return samples;
}

// The odometry starts 2 degrees off level and turns its pitch by another 1.5 degrees on the way.
std::vector<StampedPose> driftingOdometry()
{
  const Eigen::Quaterniond start(Eigen::AngleAxisd(2.0 * M_PI / 180.0, Eigen::Vector3d::UnitX()));
  std::vector<StampedPose> poses;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = start.toRotationMatrix() * truth(0.0).linear();
  const double rate = 1.5 * M_PI / 180.0 / kDuration;
  for (int i = 0; i <= static_cast<int>(kDuration * 10.0); ++i) {
    const double t = 0.1 * i;
    if (i > 0) {
      const Eigen::Isometry3d a = truth(t - 0.1);
      Eigen::Isometry3d step = a.inverse() * truth(t);
      step.linear() = step.linear() *
        Eigen::AngleAxisd(rate * 0.1, Eigen::Vector3d::UnitY()).toRotationMatrix();
      pose = pose * step;
    }
    StampedPose stamped;
    stamped.stamp_sec = kStart + t;
    stamped.rotation = Eigen::Quaterniond(pose.linear()).normalized();
    stamped.translation = pose.translation();
    poses.push_back(stamped);
  }
  return poses;
}

Eigen::Isometry3d toIsometry(const StampedPose & pose)
{
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = pose.rotation.toRotationMatrix();
  out.translation() = pose.translation;
  return out;
}

double largestTilt(const std::vector<StampedPose> & odometry, const Result & result)
{
  double largest = 0.0;
  for (const StampedPose & pose : odometry) {
    const Eigen::Vector3d up =
      result.correct(pose.stamp_sec, toIsometry(pose)).linear().transpose().col(2);
    const Eigen::Vector3d true_up = truth(pose.stamp_sec - kStart).linear().transpose().col(2);
    largest = std::max(largest, std::acos(std::min(1.0, up.dot(true_up))));
  }
  return largest * 180.0 / M_PI;
}

double largestHeightError(const std::vector<StampedPose> & odometry, const Result & result)
{
  double largest = 0.0;
  for (const StampedPose & pose : odometry) {
    largest = std::max(
      largest, std::abs(
        result.correct(pose.stamp_sec, toIsometry(pose)).translation().z() -
        truth(pose.stamp_sec - kStart).translation().z()));
  }
  return largest;
}

}  // namespace

TEST(ImuSmoothing, TakesOutTheTiltOfTheOdometry)
{
  const std::vector<StampedPose> odometry = driftingOdometry();
  const Result none;  // not ok: gives the odometry back
  EXPECT_GT(largestTilt(odometry, none), 1.9);
  EXPECT_GT(largestHeightError(odometry, none), 0.4);

  const Result result = smooth(odometry, imuSamples(), bodyFromImu(), Config());
  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_EQ(result.spans_without_imu, 0U);
  EXPECT_DOUBLE_EQ(result.accel_scale, 1.0);
  EXPECT_LT(largestTilt(odometry, result), 0.3);
  EXPECT_LT(largestHeightError(odometry, result), 0.1);
  EXPECT_LT((result.gyro_bias - kGyroBias).norm(), 5.0e-4);
  EXPECT_LT((result.accel_bias - kAccelBias).norm(), 0.03);
  EXPECT_NEAR(result.initial_tilt * 180.0 / M_PI, 2.0, 0.3);

  // The origin and the heading stay those of the odometry's first pose.
  const Eigen::Isometry3d first = toIsometry(odometry.front());
  const Eigen::Isometry3d corrected = result.correct(odometry.front().stamp_sec, first);
  EXPECT_LT((corrected.translation() - first.translation()).norm(), 1.0e-3);
  const Eigen::AngleAxisd turn(corrected.linear() * first.linear().transpose());
  EXPECT_LT(std::abs(turn.angle() * turn.axis().z()), 1.0e-3);
}

TEST(ImuSmoothing, ReadsAccelerationInG)
{
  const std::vector<StampedPose> odometry = driftingOdometry();
  const Result meters = smooth(odometry, imuSamples(), bodyFromImu(), Config());
  const Result g = smooth(odometry, imuSamples(9.81), bodyFromImu(), Config());
  ASSERT_TRUE(g.ok) << g.error;
  EXPECT_DOUBLE_EQ(g.accel_scale, 9.81);
  EXPECT_LT((g.smoothed.back().translation - meters.smoothed.back().translation).norm(), 1.0e-6);
}

TEST(ImuSmoothing, GoesOverAGapInTheImu)
{
  const std::vector<StampedPose> odometry = driftingOdometry();
  std::vector<ImuSample> samples;
  for (const ImuSample & sample : imuSamples()) {
    if (sample.stamp_sec < kStart + 60.0 || sample.stamp_sec > kStart + 75.0) {
      samples.push_back(sample);
    }
  }
  const Result result = smooth(odometry, samples, bodyFromImu(), Config());
  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_GE(result.spans_without_imu, 15U);
  EXPECT_LE(result.spans_without_imu, 17U);
  EXPECT_LT(largestTilt(odometry, result), 0.4);
}

TEST(ImuSmoothing, GivesTheOdometryBackWhenTheImuDoesNotFit)
{
  const std::vector<StampedPose> odometry = driftingOdometry();
  const Eigen::Isometry3d pose = toIsometry(odometry[50]);
  const auto refused = [&](const Result & result, const std::string & why) {
      EXPECT_FALSE(result.ok);
      EXPECT_NE(result.error.find(why), std::string::npos) << result.error;
      EXPECT_TRUE(result.correct(odometry[50].stamp_sec, pose).isApprox(pose, 0.0));
    };
  refused(smooth(odometry, {}, bodyFromImu(), Config()), "no IMU samples");
  // Without its true place on the body the IMU cannot be made to agree with the odometry.
  refused(smooth(odometry, imuSamples(), Eigen::Isometry3d::Identity(), Config()), "");
  refused(smooth(odometry, imuSamples(100.0), bodyFromImu(), Config()), "neither gravity");
  std::vector<ImuSample> half = imuSamples();
  half.resize(half.size() / 3U);
  refused(smooth(odometry, half, bodyFromImu(), Config()), "do not cover");
}
