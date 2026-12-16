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

#include "graph_based_slam/slam_health_monitor.hpp"

namespace graphslam
{
namespace health
{
namespace
{

bool hasValue(const CheckStatus & status, const std::string & key)
{
  for (const auto & kv : status.values) {
    if (kv.first == key) {
      return true;
    }
  }
  return false;
}

std::uint64_t eventCount(const EventLatch & latch, const std::string & code)
{
  const auto it = latch.counts().find(code);
  return it == latch.counts().end() ? 0 : it->second;
}

TEST(EventLatch, LaterMilderEventKeepsRecentButNotTheLatch)
{
  EventLatch latch(1.0);
  latch.record(0.0, Level::kError, "A", "severe");
  latch.record(0.5, Level::kWarn, "B", "mild");
  EXPECT_EQ(latch.latched().code, "A");
  EXPECT_FALSE(latch.active(1.2));  // the error is older than the hold
  EXPECT_TRUE(latch.recent(1.2));  // the warning is not
  EXPECT_FALSE(latch.recent(1.6));
}

// ----------------------------------------------------------------- streams

TEST(StreamMonitor, StaleBeforeFirstMessage)
{
  StreamMonitor monitor("lidar_stream", StreamConfig{});
  EXPECT_EQ(monitor.evaluate(0.0).level, Level::kStale);
}

TEST(StreamMonitor, SteadyStreamIsOk)
{
  StreamConfig config;
  config.min_rate_hz = 5.0;
  StreamMonitor monitor("lidar_stream", config);
  for (int i = 0; i <= 30; ++i) {
    monitor.onMessage(100.0 + 0.1 * i, 0.1 * i);
  }
  const CheckStatus status = monitor.evaluate(3.0);
  EXPECT_EQ(status.level, Level::kOk) << status.message;
  EXPECT_TRUE(hasValue(status, "rate_hz"));
}

TEST(StreamMonitor, TimeoutIsError)
{
  StreamMonitor monitor("imu_stream", StreamConfig{});
  monitor.onMessage(10.0, 0.0);
  EXPECT_EQ(monitor.evaluate(0.5).level, Level::kOk);
  const CheckStatus status = monitor.evaluate(1.5);
  EXPECT_EQ(status.level, Level::kError);
  EXPECT_NE(status.message.find("HEALTH_STREAM_TIMEOUT"), std::string::npos);
}

TEST(StreamMonitor, LowRateIsWarn)
{
  StreamConfig config;
  config.min_rate_hz = 5.0;
  config.timeout_sec = 0.0;
  StreamMonitor monitor("lidar_stream", config);
  for (int i = 0; i <= 6; ++i) {
    monitor.onMessage(0.5 * i, 0.5 * i);  // 2 Hz
  }
  const CheckStatus status = monitor.evaluate(3.0);
  EXPECT_EQ(status.level, Level::kWarn);
  EXPECT_NE(status.message.find("HEALTH_STREAM_LOW_RATE"), std::string::npos);
}

TEST(StreamMonitor, RateIsNotJudgedBeforeTheWindowFills)
{
  StreamConfig config;
  config.min_rate_hz = 5.0;
  StreamMonitor monitor("lidar_stream", config);
  monitor.onMessage(0.0, 0.0);
  EXPECT_EQ(monitor.evaluate(0.5).level, Level::kOk);
}

TEST(StreamMonitor, NonMonotonicStampIsLatchedError)
{
  StreamConfig config;
  config.event_hold_sec = 2.0;
  config.timeout_sec = 0.0;
  StreamMonitor monitor("odom_stream", config);
  monitor.onMessage(5.0, 0.0);
  monitor.onMessage(4.9, 0.1);
  CheckStatus status = monitor.evaluate(0.2);
  EXPECT_EQ(status.level, Level::kError);
  EXPECT_NE(status.message.find("HEALTH_STAMP_NONMONOTONIC"), std::string::npos);
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_STAMP_NONMONOTONIC"), 1u);
  // The latch expires after event_hold_sec; the count stays.
  status = monitor.evaluate(3.0);
  EXPECT_EQ(status.level, Level::kOk);
  EXPECT_TRUE(hasValue(status, "events.HEALTH_STAMP_NONMONOTONIC"));
}

TEST(StreamMonitor, StampGapIsWarn)
{
  StreamConfig config;
  config.timeout_sec = 0.0;
  StreamMonitor monitor("lidar_stream", config);
  for (int i = 0; i < 10; ++i) {
    monitor.onMessage(0.1 * i, 0.1 * i);
  }
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_STAMP_GAP"), 0u);
  monitor.onMessage(0.9 + 0.5, 1.4);  // four scans missing
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_STAMP_GAP"), 1u);
  EXPECT_EQ(monitor.evaluate(1.5).level, Level::kWarn);
}

TEST(StreamMonitor, LatencyCheckIsOptIn)
{
  StreamConfig config;
  config.timeout_sec = 0.0;
  StreamMonitor off("lidar_stream", config);
  off.onMessage(0.0, 100.0);
  EXPECT_EQ(off.evaluate(100.0).level, Level::kOk);

  config.max_latency_sec = 0.2;
  StreamMonitor on("lidar_stream", config);
  on.onMessage(0.0, 0.5);
  const CheckStatus status = on.evaluate(0.5);
  EXPECT_EQ(status.level, Level::kWarn);
  EXPECT_NE(status.message.find("HEALTH_STREAM_LATENCY"), std::string::npos);
}

// -------------------------------------------------------------------- scans

ScanStats makeScan(std::size_t valid_far, std::size_t near, std::size_t nonfinite)
{
  ScanStats stats;
  for (std::size_t i = 0; i < valid_far; ++i) {
    stats.addPoint(10.0, 0.0, 0.0, 0.5);
  }
  for (std::size_t i = 0; i < near; ++i) {
    stats.addPoint(0.1, 0.1, 0.0, 0.5);
  }
  for (std::size_t i = 0; i < nonfinite; ++i) {
    stats.addPoint(std::nan(""), 0.0, 0.0, 0.5);
  }
  return stats;
}

TEST(ScanStats, ClassifiesPoints)
{
  ScanStats stats;
  stats.addPoint(0.0, 0.0, 0.0, 0.5);
  stats.addPoint(std::nan(""), 1.0, 1.0, 0.5);
  stats.addPoint(0.2, 0.0, 0.0, 0.5);
  stats.addPoint(5.0, 0.0, 0.0, 0.5);
  EXPECT_EQ(stats.total, 4u);
  EXPECT_EQ(stats.zero, 1u);
  EXPECT_EQ(stats.nonfinite, 1u);
  EXPECT_EQ(stats.near, 1u);
  EXPECT_EQ(stats.valid(), 2u);
}

TEST(ScanMonitor, HealthyScansAreOk)
{
  ScanMonitor monitor(ScanConfig{});
  for (int i = 0; i < 20; ++i) {
    monitor.onScan(0.1 * i, makeScan(1000, 10, 50));
  }
  const CheckStatus status = monitor.evaluate(2.0);
  EXPECT_EQ(status.level, Level::kOk) << status.message;
}

TEST(ScanMonitor, TooFewPointsIsError)
{
  ScanMonitor monitor(ScanConfig{});
  monitor.onScan(0.0, makeScan(20, 0, 5000));
  const CheckStatus status = monitor.evaluate(0.0);
  EXPECT_EQ(status.level, Level::kError);
  EXPECT_NE(status.message.find("HEALTH_SCAN_TOO_FEW_POINTS"), std::string::npos);
}

TEST(ScanMonitor, SuddenPointDropIsWarn)
{
  ScanMonitor monitor(ScanConfig{});
  for (int i = 0; i < 20; ++i) {
    monitor.onScan(0.1 * i, makeScan(1000, 0, 0));
  }
  monitor.onScan(2.0, makeScan(200, 0, 0));
  const CheckStatus status = monitor.evaluate(2.0);
  EXPECT_EQ(status.level, Level::kWarn);
  EXPECT_NE(status.message.find("HEALTH_SCAN_POINT_DROP"), std::string::npos);
}

TEST(ScanMonitor, BlockageLevels)
{
  ScanMonitor warn(ScanConfig{});
  warn.onScan(0.0, makeScan(600, 400, 0));
  EXPECT_EQ(warn.evaluate(0.0).level, Level::kWarn);
  EXPECT_NE(warn.evaluate(0.0).message.find("HEALTH_SCAN_BLOCKAGE"), std::string::npos);

  ScanMonitor error(ScanConfig{});
  error.onScan(0.0, makeScan(100, 900, 0));
  EXPECT_EQ(error.evaluate(0.0).level, Level::kError);
}

TEST(ScanMonitor, UnreadableScanIsError)
{
  ScanMonitor monitor(ScanConfig{});
  monitor.onUnreadableScan(0.0, "no FLOAT32 x field");
  EXPECT_EQ(monitor.evaluate(0.0).level, Level::kError);
}

// ---------------------------------------------------------------------- IMU

ImuSample imuSample(double stamp, const Eigen::Vector3d & gyro, double accel_noise = 0.0)
{
  ImuSample sample;
  sample.stamp = stamp;
  sample.gyro = gyro;
  sample.accel = Eigen::Vector3d(0.0, 0.0, 9.81 + accel_noise);
  return sample;
}

TEST(ImuMonitor, FrozenReadingsAreError)
{
  ImuConfig config;
  config.frozen_samples = 10;
  ImuMonitor monitor(config);
  for (int i = 0; i < 9; ++i) {
    monitor.onImu(0.01 * i, imuSample(0.01 * i, Eigen::Vector3d(0.01, 0.0, 0.0)));
  }
  EXPECT_EQ(monitor.evaluate(0.1).level, Level::kOk);
  for (int i = 9; i < 12; ++i) {
    monitor.onImu(0.01 * i, imuSample(0.01 * i, Eigen::Vector3d(0.01, 0.0, 0.0)));
  }
  const CheckStatus status = monitor.evaluate(0.12);
  EXPECT_EQ(status.level, Level::kError);
  EXPECT_NE(status.message.find("HEALTH_IMU_FROZEN"), std::string::npos);
}

TEST(ImuMonitor, NoisyReadingsAreNotFrozen)
{
  ImuConfig config;
  config.frozen_samples = 10;
  ImuMonitor monitor(config);
  for (int i = 0; i < 100; ++i) {
    monitor.onImu(0.01 * i, imuSample(0.01 * i, Eigen::Vector3d::Zero(), 1e-4 * (i % 3)));
  }
  EXPECT_EQ(monitor.evaluate(1.0).level, Level::kOk);
}

TEST(ImuMonitor, NonFiniteAndSaturation)
{
  ImuConfig config;
  config.gyro_saturation = 30.0;
  ImuMonitor monitor(config);
  monitor.onImu(0.0, imuSample(0.0, Eigen::Vector3d(31.0, 0.0, 0.0)));
  EXPECT_EQ(monitor.evaluate(0.0).level, Level::kWarn);
  monitor.onImu(0.01, imuSample(0.01, Eigen::Vector3d(std::nan(""), 0.0, 0.0)));
  EXPECT_EQ(monitor.evaluate(0.01).level, Level::kError);
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_IMU_NONFINITE"), 1u);
}

TEST(ImuMonitor, IntegratesGyroRotation)
{
  ImuMonitor monitor(ImuConfig{});
  for (int i = 0; i <= 200; ++i) {
    monitor.onImu(0.005 * i, imuSample(0.005 * i, Eigen::Vector3d(0.0, 0.0, 1.0)));
  }
  double angle = 0.0;
  ASSERT_TRUE(monitor.integratedRotationAngle(0.2, 0.7, &angle));
  EXPECT_NEAR(angle, 0.5, 1e-9);
  // Outside the buffered samples there is nothing to integrate.
  EXPECT_FALSE(monitor.integratedRotationAngle(2.0, 2.1, &angle));
}

TEST(ImuMonitor, IntegrationRefusesGaps)
{
  ImuMonitor monitor(ImuConfig{});
  monitor.onImu(0.0, imuSample(0.0, Eigen::Vector3d::UnitZ()));
  monitor.onImu(0.5, imuSample(0.5, Eigen::Vector3d::UnitZ()));
  double angle = 0.0;
  EXPECT_FALSE(monitor.integratedRotationAngle(0.1, 0.4, &angle));
}

// ----------------------------------------------------------------- odometry

OdomSample odomSample(double stamp, const Eigen::Vector3d & position, double yaw)
{
  OdomSample sample;
  sample.stamp = stamp;
  sample.position = position;
  sample.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  return sample;
}

TEST(OdometryMonitor, SmoothMotionIsOk)
{
  OdometryMonitor monitor(OdomConfig{});
  for (int i = 0; i < 50; ++i) {
    const double t = 0.1 * i;
    monitor.onOdometry(t, odomSample(t, Eigen::Vector3d(2.0 * t, 0.0, 0.0), 0.3 * t), nullptr);
  }
  const CheckStatus status = monitor.evaluate(5.0);
  EXPECT_EQ(status.level, Level::kOk) << status.message;
}

TEST(OdometryMonitor, PositionJumpExceedsSpeedLimit)
{
  OdometryMonitor monitor(OdomConfig{});
  monitor.onOdometry(0.0, odomSample(0.0, Eigen::Vector3d::Zero(), 0.0), nullptr);
  monitor.onOdometry(0.1, odomSample(0.1, Eigen::Vector3d(0.1, 0.0, 0.0), 0.0), nullptr);
  monitor.onOdometry(0.2, odomSample(0.2, Eigen::Vector3d(5.0, 0.0, 0.0), 0.0), nullptr);
  const CheckStatus status = monitor.evaluate(0.2);
  EXPECT_EQ(status.level, Level::kError);
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_ODOM_SPEED_LIMIT"), 1u);
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_ODOM_ACCEL_JUMP"), 1u);
}

TEST(OdometryMonitor, RotationJumpExceedsAngularRate)
{
  OdometryMonitor monitor(OdomConfig{});
  monitor.onOdometry(0.0, odomSample(0.0, Eigen::Vector3d::Zero(), 0.0), nullptr);
  monitor.onOdometry(0.1, odomSample(0.1, Eigen::Vector3d::Zero(), 1.5), nullptr);
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_ODOM_ANGULAR_RATE"), 1u);
}

TEST(OdometryMonitor, NonFinitePoseIsError)
{
  OdometryMonitor monitor(OdomConfig{});
  monitor.onOdometry(
    0.0, odomSample(0.0, Eigen::Vector3d(std::nan(""), 0.0, 0.0), 0.0), nullptr);
  EXPECT_EQ(monitor.evaluate(0.0).level, Level::kError);
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_ODOM_NONFINITE"), 1u);
}

TEST(OdometryMonitor, CovarianceEllipse)
{
  OdometryMonitor monitor(OdomConfig{});
  OdomSample sample = odomSample(0.0, Eigen::Vector3d::Zero(), 0.0);
  monitor.onOdometry(0.0, sample, nullptr);  // all-zero covariance: skipped
  EXPECT_EQ(monitor.evaluate(0.0).level, Level::kOk);
  sample.stamp = 0.1;
  sample.covariance[0] = 0.01;  // 3 * 0.1 = 0.3 m
  sample.covariance[7] = 0.01;
  monitor.onOdometry(0.1, sample, nullptr);
  EXPECT_EQ(monitor.evaluate(0.1).level, Level::kOk);
  sample.stamp = 0.2;
  sample.covariance[0] = 0.36;  // 3 * 0.6 = 1.8 m
  monitor.onOdometry(0.2, sample, nullptr);
  EXPECT_EQ(monitor.evaluate(0.2).level, Level::kError);
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_ODOM_COVARIANCE"), 1u);
}

// The gyro turns at 0.5 rad/s about z. The IMU is mounted with an unknown
// rotation, so the odometry turns about another axis by the same angle.
void feedImu(ImuMonitor & imu, double t_end)
{
  const Eigen::Vector3d gyro_in_imu_frame =
    Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 1.0, 0.0).normalized()) *
    Eigen::Vector3d(0.0, 0.0, 0.5);
  for (int i = 0; 0.005 * i <= t_end + 1e-9; ++i) {
    imu.onImu(0.005 * i, imuSample(0.005 * i, gyro_in_imu_frame));
  }
}

TEST(OdometryMonitor, ConsistentGyroIsOkWhateverTheMounting)
{
  ImuMonitor imu(ImuConfig{});
  feedImu(imu, 5.0);
  OdometryMonitor monitor(OdomConfig{});
  for (int i = 0; i < 40; ++i) {
    const double t = 0.1 * i;
    monitor.onOdometry(t, odomSample(t, Eigen::Vector3d(t, 0.0, 0.0), 0.5 * t), &imu);
  }
  const CheckStatus status = monitor.evaluate(4.0);
  EXPECT_EQ(status.level, Level::kOk) << status.message;
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_ODOM_IMU_ROTATION_MISMATCH"), 0u);
}

TEST(OdometryMonitor, OdometryRotationThatTheGyroDidNotSeeIsDetected)
{
  ImuMonitor imu(ImuConfig{});
  feedImu(imu, 5.0);
  OdometryMonitor monitor(OdomConfig{});
  double yaw = 0.0;
  for (int i = 0; i < 40; ++i) {
    const double t = 0.1 * i;
    yaw += 0.05;
    if (i == 30) {
      yaw += 0.4;  // a registration failure flips the heading by ~23 degrees
    }
    monitor.onOdometry(t, odomSample(t, Eigen::Vector3d(t, 0.0, 0.0), yaw), &imu);
  }
  const CheckStatus status = monitor.evaluate(4.0);
  EXPECT_EQ(status.level, Level::kError) << status.message;
  EXPECT_GE(eventCount(monitor.events(), "HEALTH_ODOM_IMU_ROTATION_MISMATCH"), 1u);
}

TEST(OdometryMonitor, UncoveredImuIntervalsAreSkipped)
{
  ImuMonitor imu(ImuConfig{});
  feedImu(imu, 1.0);
  OdometryMonitor monitor(OdomConfig{});
  for (int i = 0; i < 10; ++i) {
    const double t = 100.0 + 0.1 * i;  // a different clock than the IMU
    monitor.onOdometry(t, odomSample(t, Eigen::Vector3d::Zero(), 0.0), &imu);
  }
  const CheckStatus status = monitor.evaluate(101.0);
  EXPECT_EQ(status.level, Level::kOk);
  bool found = false;
  for (const auto & kv : status.values) {
    if (kv.first == "imu_uncovered_steps") {
      EXPECT_EQ(kv.second, "9");
      found = true;
    }
  }
  EXPECT_TRUE(found);
}

// ------------------------------------------------------------------ summary

TEST(SectorConsistencyMonitor, NothingReceivedIsOkNotStale)
{
  SectorConsistencyMonitor monitor(SectorConfig{});
  const CheckStatus status = monitor.evaluate(0.0);
  EXPECT_EQ(status.level, Level::kOk);
  EXPECT_NE(status.message.find("point_to_plane_diagnostics"), std::string::npos);
}

TEST(SectorConsistencyMonitor, ReadsTheMedianSoSingleScansDoNotRaiseIt)
{
  SectorConsistencyMonitor monitor(SectorConfig{});
  // 10 Hz, 0.03 m with every third scan (from the third) at 0.5 m: the median stays low.
  for (int i = 0; i < 30; ++i) {
    const double t = 0.1 * i;
    monitor.onSample(t, t, i % 3 == 2 ? 0.5 : 0.03, 1);
  }
  const CheckStatus status = monitor.evaluate(3.0);
  EXPECT_EQ(status.level, Level::kOk);
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_SECTOR_DISAGREEMENT"), 0U);
  EXPECT_TRUE(hasValue(status, "median_m"));
}

TEST(SectorConsistencyMonitor, ASustainedDisagreementWarnsOnceAndHolds)
{
  SectorConfig config;
  config.event_hold_sec = 5.0;
  SectorConsistencyMonitor monitor(config);
  double t = 0.0;
  for (; t < 2.0; t += 0.1) {
    monitor.onSample(t, t, 0.03, 0);
  }
  for (; t < 6.0; t += 0.1) {  // a truck closing in: 0.18 m for 4 s
    monitor.onSample(t, t, 0.18, 3);
  }
  CheckStatus status = monitor.evaluate(t);
  EXPECT_EQ(status.level, Level::kWarn);
  EXPECT_NE(status.message.find("HEALTH_SECTOR_DISAGREEMENT"), std::string::npos);
  EXPECT_NE(status.message.find("sector 3"), std::string::npos);
  // One rise, one event, however many scans it lasted.
  EXPECT_EQ(eventCount(monitor.events(), "HEALTH_SECTOR_DISAGREEMENT"), 1U);
  for (; t < 8.0; t += 0.1) {
    monitor.onSample(t, t, 0.03, 0);
  }
  // Below again, but the check holds for event_hold_sec after the last scan that raised it...
  EXPECT_EQ(monitor.evaluate(t).level, Level::kWarn);
  // ...and then clears.
  for (; t < 12.5; t += 0.1) {
    monitor.onSample(t, t, 0.03, 0);
  }
  EXPECT_EQ(monitor.evaluate(t).level, Level::kOk);
}

TEST(SectorConsistencyMonitor, ErrorLevelNonFiniteSamplesAndTimeGoingBack)
{
  SectorConfig config;
  config.error_m = 0.3;
  SectorConsistencyMonitor monitor(config);
  for (int i = 0; i < 10; ++i) {
    monitor.onSample(0.1 * i, 0.1 * i, 0.4, 2);
    monitor.onSample(0.1 * i, 0.1 * i, std::nan(""), 2);  // ignored
  }
  EXPECT_EQ(monitor.evaluate(1.0).level, Level::kError);
  // A restarted bag: the window starts over, and too few samples give no judgement.
  SectorConfig quiet;
  quiet.event_hold_sec = 0.0;
  SectorConsistencyMonitor restarted(quiet);
  for (int i = 0; i < 10; ++i) {
    restarted.onSample(0.1 * i, 100.0 + 0.1 * i, 0.4, 2);
  }
  restarted.onSample(2.0, 0.0, 0.01, 0);
  EXPECT_EQ(restarted.evaluate(2.0).level, Level::kOk);
}

TEST(Summary, ReportsTheWorstCheck)
{
  CheckStatus ok;
  ok.name = "a";
  CheckStatus warn;
  warn.name = "b";
  warn.escalate(Level::kWarn, "x");
  CheckStatus stale;
  stale.name = "c";
  stale.level = Level::kStale;
  CheckStatus summary = summarize({ok, warn, stale});
  EXPECT_EQ(summary.level, Level::kStale);
  EXPECT_NE(summary.message.find("b=WARN"), std::string::npos);
  EXPECT_NE(summary.message.find("c=STALE"), std::string::npos);
  CheckStatus error;
  error.name = "d";
  error.escalate(Level::kError, "y");
  summary = summarize({ok, error, stale});
  EXPECT_EQ(summary.level, Level::kError);
  EXPECT_EQ(summarize({ok}).message, "all checks OK");
}

}  // namespace
}  // namespace health
}  // namespace graphslam
