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

#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>  // NOLINT(build/include_order)
#include <Eigen/Geometry>  // NOLINT(build/include_order)

#include "graph_based_slam/odometry_health_gate.hpp"

namespace graphslam
{
namespace odometry_gate
{
namespace
{

Config enabled()
{
  Config config;
  config.enable = true;
  return config;
}

Eigen::Quaterniond yaw(double angle)
{
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
}

TEST(OdometryHealthGate, DisabledAcceptsEverything)
{
  OdometryHealthGate gate{Config{}};
  EXPECT_FALSE(gate.enabled());
  EXPECT_TRUE(gate.observe(0.0, Eigen::Vector3d::Zero(), yaw(0.0)).accept);
  EXPECT_TRUE(gate.observe(0.1, Eigen::Vector3d(100.0, 0.0, 0.0), yaw(3.0)).accept);
  EXPECT_FALSE(gate.takeBreak());
}

TEST(OdometryHealthGate, SmoothOdometryIsAccepted)
{
  OdometryHealthGate gate(enabled());
  for (int i = 0; i < 100; ++i) {
    const double t = 0.1 * i;
    EXPECT_TRUE(gate.observe(t, Eigen::Vector3d(1.5 * t, 0.0, 0.0), yaw(0.2 * t)).accept) << i;
  }
  EXPECT_EQ(gate.failures(), 0u);
  EXPECT_FALSE(gate.takeBreak());
}

TEST(OdometryHealthGate, JumpRejectsUntilRecoveryThenBreaksOnce)
{
  Config config = enabled();
  config.recovery_sec = 1.05;  // clear of the 0.1 s step boundaries
  OdometryHealthGate gate(config);
  std::vector<bool> accepted;
  bool started = false;
  bool recovered = false;
  for (int i = 0; i < 60; ++i) {
    const double t = 0.1 * i;
    // A 5 m jump at scan 20; the odometry then continues from the jumped pose.
    const double x = t + (i >= 20 ? 5.0 : 0.0);
    const Decision d = gate.observe(t, Eigen::Vector3d(x, 0.0, 0.0), yaw(0.0));
    accepted.push_back(d.accept);
    if (d.failure_started) {
      started = true;
      EXPECT_EQ(i, 20);
      EXPECT_NE(d.reason.find("HEALTH_ODOM_SPEED_LIMIT"), std::string::npos) << d.reason;
    }
    if (d.recovered) {
      recovered = true;
      // The last anomaly is the acceleration back to normal speed at scan 21,
      // then recovery_sec of clean odometry.
      EXPECT_EQ(i, 32);
      EXPECT_TRUE(d.accept);
    }
  }
  EXPECT_TRUE(started);
  EXPECT_TRUE(recovered);
  for (int i = 0; i < 20; ++i) {
    EXPECT_TRUE(accepted[i]) << i;
  }
  for (int i = 20; i < 32; ++i) {
    EXPECT_FALSE(accepted[i]) << i;
  }
  for (int i = 32; i < 60; ++i) {
    EXPECT_TRUE(accepted[i]) << i;
  }
  EXPECT_EQ(gate.failures(), 1u);
  EXPECT_EQ(gate.rejectedPairs(), 12u);
  EXPECT_TRUE(gate.takeBreak());
  EXPECT_FALSE(gate.takeBreak());
}

TEST(OdometryHealthGate, HeadingFlipIsAFailure)
{
  OdometryHealthGate gate(enabled());
  gate.observe(0.0, Eigen::Vector3d::Zero(), yaw(0.0));
  const Decision d = gate.observe(0.1, Eigen::Vector3d::Zero(), yaw(1.5));
  EXPECT_FALSE(d.accept);
  EXPECT_TRUE(d.failure_started);
  EXPECT_NE(d.reason.find("HEALTH_ODOM_ANGULAR_RATE"), std::string::npos);
}

TEST(OdometryHealthGate, NonFinitePoseIsRejected)
{
  OdometryHealthGate gate(enabled());
  const Decision d = gate.observe(
    0.0, Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0), yaw(0.0));
  EXPECT_FALSE(d.accept);
}

TEST(OdometryHealthGate, SameStreamSameDecisions)
{
  // A pure function of the odometry stream (offline determinism).
  std::vector<bool> first;
  std::vector<bool> second;
  for (std::vector<bool> * out : {&first, &second}) {
    OdometryHealthGate gate(enabled());
    for (int i = 0; i < 50; ++i) {
      const double t = 0.1 * i;
      const double x = t + (i == 10 || i == 30 ? 4.0 : 0.0);
      out->push_back(gate.observe(t, Eigen::Vector3d(x, 0.0, 0.0), yaw(0.0)).accept);
    }
  }
  EXPECT_EQ(first, second);
}

}  // namespace
}  // namespace odometry_gate
}  // namespace graphslam
