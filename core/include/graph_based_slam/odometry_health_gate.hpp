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

#ifndef GRAPH_BASED_SLAM__ODOMETRY_HEALTH_GATE_HPP_
#define GRAPH_BASED_SLAM__ODOMETRY_HEALTH_GATE_HPP_

// Keeps scans from a failing odometry out of the pose graph.
//
// The backend builds its submaps from the frontend's odometry. When that
// odometry diverges (a registration failure moves the pose by metres or
// turns it by tens of degrees in one step), the scans placed with it smear
// the map, and every later submap carries the jump in its adjacent edge.
// The gate runs the kinematic odometry checks of slam_health_monitor.hpp on
// the odometry stream the backend receives:
//  - while a check fires, and for recovery_sec of odometry time after the
//    last one, no submap is created;
//  - the first submap after such a failure is marked as a break, and the
//    pose graph weakens every adjacent edge spanning the break
//    (AdjacentEdgeConfig::break_info_scale), so a loop closure or GNSS can
//    pull the segment after the failure back instead of fighting a jump
//    that the graph holds as a stiff measurement.  Without such a
//    constraint the weak edge is the only link and keeps the odometry's
//    relative pose, so the map is never worse than without the gate.
//
// With IMU samples (observeImu), a step whose odometry rotation the gyro did
// not measure is a failure too (HEALTH_ODOM_IMU_ROTATION_MISMATCH: the
// rotation angles summed over 1 s differ by imu_mismatch_rad). It catches a
// registration failure that turns the pose without moving it fast enough for
// the kinematic limits, which matters most for a LiDAR-only odometry.
//
// It is a pure function of the odometry stream (time is the odometry
// stamp), so offline runs stay deterministic.

#include <cstdint>
#include <map>
#include <string>

#include <Eigen/Core>  // NOLINT(build/include_order)
#include <Eigen/Geometry>  // NOLINT(build/include_order)

#include "graph_based_slam/slam_health_monitor.hpp"

namespace graphslam
{
namespace odometry_gate
{

struct Config
{
  bool enable {false};
  double max_linear_speed {30.0};
  double max_linear_accel {50.0};
  double max_angular_rate {10.0};
  // Odometry time without a new anomaly before submaps are created again.
  double recovery_sec {1.0};
  // Odometry/gyro rotation mismatch over 1 s that is a failure [rad], when IMU samples are
  // given; <= 0 disables.
  double imu_mismatch_rad {0.35};
};

struct Decision
{
  // False: do not create a submap from this odometry/scan pair.
  bool accept {true};
  // True on the pair where a failure starts (for logging).
  bool failure_started {false};
  // True on the pair where submaps may be created again (for logging).
  bool recovered {false};
  // The reason code of the latest anomaly when failure_started.
  std::string reason;
};

class OdometryHealthGate
{
public:
  explicit OdometryHealthGate(const Config & config)
  : config_(config), monitor_(monitorConfig(config)), imu_(health::ImuConfig{}) {}

  bool enabled() const {return config_.enable;}

  // Gyro [rad/s] and acceleration samples, in stamp order with the odometry; stamps on the
  // odometry's clock. Odometry steps the samples do not cover are not compared.
  void observeImu(double stamp_sec, const Eigen::Vector3d & gyro, const Eigen::Vector3d & accel)
  {
    if (!config_.enable || config_.imu_mismatch_rad <= 0.0) {
      return;
    }
    health::ImuSample sample;
    sample.stamp = stamp_sec;
    sample.gyro = gyro;
    sample.accel = accel;
    imu_.onImu(stamp_sec, sample);
    has_imu_ = true;
  }

  Decision observe(
    double stamp_sec, const Eigen::Vector3d & position, const Eigen::Quaterniond & orientation)
  {
    Decision decision;
    if (!config_.enable) {
      return decision;
    }
    health::OdomSample sample;
    sample.stamp = stamp_sec;
    sample.position = position;
    sample.orientation = orientation;
    monitor_.onOdometry(stamp_sec, sample, has_imu_ ? &imu_ : nullptr);
    const health::EventLatch & events = monitor_.events();
    const bool unhealthy = events.recent(stamp_sec);
    if (unhealthy) {
      decision.accept = false;
      if (!failing_) {
        failing_ = true;
        decision.failure_started = true;
        decision.reason = events.latched().code + ": " + events.latched().detail;
        ++failures_;
      }
      rejected_ += 1;
      return decision;
    }
    if (failing_) {
      failing_ = false;
      decision.recovered = true;
      pending_break_ = true;
    }
    return decision;
  }

  // Call when a submap is created from an accepted pair: true once, for the
  // first submap after a failure.
  bool takeBreak()
  {
    const bool value = pending_break_;
    pending_break_ = false;
    return value;
  }

  bool failing() const {return failing_;}
  std::uint64_t failures() const {return failures_;}
  std::uint64_t rejectedPairs() const {return rejected_;}
  const std::map<std::string, std::uint64_t> & eventCounts() const
  {
    return monitor_.events().counts();
  }
  // Odometry steps compared with the gyro, and steps the IMU samples did not cover.
  std::uint64_t imuStepsChecked() const {return monitor_.imuStepsChecked();}
  std::uint64_t imuStepsUncovered() const {return monitor_.imuStepsUncovered();}

private:
  static health::OdomConfig monitorConfig(const Config & config)
  {
    health::OdomConfig odom;
    odom.max_linear_speed = config.max_linear_speed;
    odom.max_linear_accel = config.max_linear_accel;
    odom.max_angular_rate = config.max_angular_rate;
    odom.covariance_ellipse_scale = 0.0;
    odom.imu_mismatch_window_sec = config.imu_mismatch_rad > 0.0 ? 1.0 : 0.0;
    odom.imu_mismatch_warn_rad = config.imu_mismatch_rad;
    odom.imu_mismatch_error_rad = config.imu_mismatch_rad;
    odom.event_hold_sec = config.recovery_sec;
    return odom;
  }

  Config config_;
  health::OdometryMonitor monitor_;
  health::ImuMonitor imu_;
  bool has_imu_ {false};
  bool failing_ {false};
  bool pending_break_ {false};
  std::uint64_t failures_ {0};
  std::uint64_t rejected_ {0};
};

}  // namespace odometry_gate
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__ODOMETRY_HEALTH_GATE_HPP_
