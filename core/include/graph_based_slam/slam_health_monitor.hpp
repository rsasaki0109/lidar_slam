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

#ifndef GRAPH_BASED_SLAM__SLAM_HEALTH_MONITOR_HPP_
#define GRAPH_BASED_SLAM__SLAM_HEALTH_MONITOR_HPP_

// Runtime failure detection for a running LiDAR(-inertial) SLAM system.
//
// The checks are pure (no ROS types) so that they can be unit tested; the
// ROS 2 shell (src/slam_health_monitor_node.cpp) feeds them message stamps,
// receive times, point statistics, IMU samples and odometry poses, and
// publishes the result as diagnostic_msgs/DiagnosticArray.
//
// The checks follow established open-source monitors:
//  - stream timeout / minimum rate: Autoware topic_state_monitor;
//  - LiDAR blockage from the share of very near returns and sudden point
//    count drops: Autoware blockage_diag (no-return / near-return ratio);
//  - odometry speed limit: LIO-SAM imuPreintegration failureDetection()
//    (velocity above 30 m/s is treated as a divergence);
//  - odometry against an independent dead-reckoning source over the same
//    interval: Autoware pose_instability_detector.  Here the reference is
//    the integrated IMU gyro.  Only the rotation *angle* is compared, which
//    is invariant to the (unknown) IMU-to-base extrinsic rotation, so the
//    check needs no calibration;
//  - pose covariance error ellipse: Autoware localization_error_monitor.
//
// Every anomaly is recorded as an event with a stable reason code
// (HEALTH_*).  An event keeps its check at the event's level for
// event_hold_sec, so a one-scan jump is not lost between two diagnostics
// publications.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>  // NOLINT(build/include_order)
#include <Eigen/Eigenvalues>  // NOLINT(build/include_order)
#include <Eigen/Geometry>  // NOLINT(build/include_order)

namespace graphslam
{
namespace health
{

// Numeric values match diagnostic_msgs/DiagnosticStatus.
enum class Level : std::uint8_t
{
  kOk = 0,
  kWarn = 1,
  kError = 2,
  kStale = 3
};

// Severity order used to merge levels: OK < WARN < STALE < ERROR.
inline int severity(Level level)
{
  switch (level) {
    case Level::kOk:
      return 0;
    case Level::kWarn:
      return 1;
    case Level::kStale:
      return 2;
    case Level::kError:
      return 3;
  }
  return 3;
}

inline const char * levelName(Level level)
{
  switch (level) {
    case Level::kOk:
      return "OK";
    case Level::kWarn:
      return "WARN";
    case Level::kStale:
      return "STALE";
    case Level::kError:
      return "ERROR";
  }
  return "ERROR";
}

inline std::string formatDouble(double value, int precision = 3)
{
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", precision, value);
  return std::string(buffer);
}

struct CheckStatus
{
  std::string name;
  Level level {Level::kOk};
  std::string message {"OK"};
  std::vector<std::pair<std::string, std::string>> values;

  // Raise the level; a message of the same (non-OK) level is appended.
  void escalate(Level new_level, const std::string & new_message)
  {
    if (severity(new_level) > severity(level)) {
      level = new_level;
      message = new_message;
    } else if (new_level == level && level != Level::kOk) {
      message += "; " + new_message;
    }
  }

  void add(const std::string & key, const std::string & value)
  {
    values.emplace_back(key, value);
  }
};

struct Event
{
  Level level {Level::kOk};
  std::string code;
  std::string detail;
  double time {0.0};
};

// Keeps the most severe recent event for hold_sec and counts every event by
// reason code.
class EventLatch
{
public:
  explicit EventLatch(double hold_sec = 5.0)
  : hold_sec_(hold_sec) {}

  void record(double now, Level level, const std::string & code, const std::string & detail)
  {
    ++counts_[code];
    last_any_time_ = now;
    if (!active(now) || severity(level) >= severity(latched_.level)) {
      latched_.level = level;
      latched_.code = code;
      latched_.detail = detail;
      latched_.time = now;
      has_event_ = true;
    }
  }

  bool active(double now) const
  {
    return has_event_ && now - latched_.time <= hold_sec_;
  }

  // Any event (of any level) within hold_sec; active() only follows the
  // latched, most severe one.
  bool recent(double now) const
  {
    return has_event_ && now - last_any_time_ <= hold_sec_;
  }

  const Event & latched() const {return latched_;}

  const std::map<std::string, std::uint64_t> & counts() const {return counts_;}

  void applyTo(CheckStatus & status, double now) const
  {
    if (active(now)) {
      status.escalate(latched_.level, latched_.code + ": " + latched_.detail);
    }
    for (const auto & entry : counts_) {
      status.add("events." + entry.first, std::to_string(entry.second));
    }
  }

private:
  double hold_sec_;
  bool has_event_ {false};
  double last_any_time_ {0.0};
  Event latched_;
  std::map<std::string, std::uint64_t> counts_;
};

inline double median(std::vector<double> values)
{
  if (values.empty()) {
    return 0.0;
  }
  const std::size_t mid = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + mid, values.end());
  return values[mid];
}

// Rotation angle in [0, pi] of a (not necessarily normalised) quaternion.
inline double rotationAngle(const Eigen::Quaterniond & q)
{
  const double vec_norm = q.vec().norm();
  return 2.0 * std::atan2(vec_norm, std::abs(q.w()));
}

// ---------------------------------------------------------------------------
// Message stream: liveness, rate and header-stamp sanity.
// ---------------------------------------------------------------------------

struct StreamConfig
{
  // No message for this long is an ERROR (HEALTH_STREAM_TIMEOUT); <= 0 disables.
  double timeout_sec {1.0};
  // Receive rate below this over rate_window_sec is a WARN; <= 0 disables.
  double min_rate_hz {0.0};
  double rate_window_sec {2.0};
  // A header-stamp step larger than gap_factor times the median step is a
  // WARN (dropped messages); <= 0 disables.
  double gap_factor {3.0};
  // receive time - header stamp above this is a WARN; <= 0 disables (the
  // default, since offline playback without sim time has arbitrary offsets).
  double max_latency_sec {0.0};
  double event_hold_sec {5.0};
};

class StreamMonitor
{
public:
  StreamMonitor(std::string name, const StreamConfig & config)
  : name_(std::move(name)), config_(config), events_(config.event_hold_sec) {}

  void onMessage(double stamp_sec, double receive_sec)
  {
    if (has_message_) {
      const double step = stamp_sec - last_stamp_;
      if (step < 0.0) {
        events_.record(
          receive_sec, Level::kError, "HEALTH_STAMP_NONMONOTONIC",
          "header stamp went back by " + formatDouble(-step, 6) + " s");
      } else if (step == 0.0) {
        events_.record(
          receive_sec, Level::kWarn, "HEALTH_STAMP_DUPLICATE", "repeated header stamp");
      } else {
        if (config_.gap_factor > 0.0 && stamp_steps_.size() >= kMinStepsForGap) {
          const double typical = median(
            std::vector<double>(stamp_steps_.begin(), stamp_steps_.end()));
          if (step > config_.gap_factor * typical) {
            events_.record(
              receive_sec, Level::kWarn, "HEALTH_STAMP_GAP",
              "stamp step " + formatDouble(step) + " s vs typical " + formatDouble(typical) +
              " s");
          }
        }
        stamp_steps_.push_back(step);
        if (stamp_steps_.size() > kMaxSteps) {
          stamp_steps_.pop_front();
        }
      }
    } else {
      first_receive_ = receive_sec;
    }
    if (config_.max_latency_sec > 0.0) {
      const double latency = receive_sec - stamp_sec;
      if (latency > config_.max_latency_sec) {
        events_.record(
          receive_sec, Level::kWarn, "HEALTH_STREAM_LATENCY",
          "latency " + formatDouble(latency) + " s");
      }
      last_latency_ = latency;
    }
    has_message_ = true;
    last_stamp_ = stamp_sec;
    last_receive_ = receive_sec;
    ++count_;
    receive_times_.push_back(receive_sec);
    while (!receive_times_.empty() &&
      receive_times_.front() < receive_sec - config_.rate_window_sec)
    {
      receive_times_.pop_front();
    }
  }

  // Receive rate over the window ending at now; negative while the window
  // has not been filled yet.
  double rate(double now) const
  {
    if (!has_message_ || config_.rate_window_sec <= 0.0 ||
      now - first_receive_ < config_.rate_window_sec)
    {
      return -1.0;
    }
    std::size_t in_window = 0;
    for (const double t : receive_times_) {
      if (t >= now - config_.rate_window_sec && t <= now) {
        ++in_window;
      }
    }
    return static_cast<double>(in_window) / config_.rate_window_sec;
  }

  CheckStatus evaluate(double now) const
  {
    CheckStatus status;
    status.name = name_;
    if (!has_message_) {
      status.level = Level::kStale;
      status.message = "no message received yet";
      return status;
    }
    const double age = now - last_receive_;
    if (config_.timeout_sec > 0.0 && age > config_.timeout_sec) {
      status.escalate(
        Level::kError, "HEALTH_STREAM_TIMEOUT: no message for " + formatDouble(age) + " s");
    }
    const double hz = rate(now);
    if (config_.min_rate_hz > 0.0 && hz >= 0.0 && hz < config_.min_rate_hz) {
      status.escalate(
        Level::kWarn, "HEALTH_STREAM_LOW_RATE: " + formatDouble(hz, 1) + " Hz < " +
        formatDouble(config_.min_rate_hz, 1) + " Hz");
    }
    events_.applyTo(status, now);
    status.add("messages", std::to_string(count_));
    status.add("age_sec", formatDouble(age));
    status.add("rate_hz", hz >= 0.0 ? formatDouble(hz, 1) : std::string("n/a"));
    if (!stamp_steps_.empty()) {
      status.add(
        "median_stamp_step_sec",
        formatDouble(median(std::vector<double>(stamp_steps_.begin(), stamp_steps_.end())), 4));
    }
    if (config_.max_latency_sec > 0.0) {
      status.add("latency_sec", formatDouble(last_latency_));
    }
    return status;
  }

  const EventLatch & events() const {return events_;}
  std::uint64_t count() const {return count_;}

private:
  static constexpr std::size_t kMinStepsForGap = 5;
  static constexpr std::size_t kMaxSteps = 50;

  std::string name_;
  StreamConfig config_;
  EventLatch events_;
  bool has_message_ {false};
  double first_receive_ {0.0};
  double last_stamp_ {0.0};
  double last_receive_ {0.0};
  double last_latency_ {0.0};
  std::uint64_t count_ {0};
  std::deque<double> receive_times_;
  std::deque<double> stamp_steps_;
};

// ---------------------------------------------------------------------------
// LiDAR scan content: too few points, sudden point drop, blockage.
// ---------------------------------------------------------------------------

struct ScanStats
{
  std::size_t total {0};
  std::size_t nonfinite {0};
  // Exactly (0, 0, 0): the "no return" encoding of several drivers.
  std::size_t zero {0};
  // Finite, non-zero returns closer than the near range.
  std::size_t near {0};

  std::size_t valid() const
  {
    const std::size_t invalid = nonfinite + zero;
    return total > invalid ? total - invalid : 0;
  }

  void addPoint(double x, double y, double z, double near_range)
  {
    ++total;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      ++nonfinite;
      return;
    }
    if (x == 0.0 && y == 0.0 && z == 0.0) {
      ++zero;
      return;
    }
    if (near_range > 0.0 && x * x + y * y + z * z < near_range * near_range) {
      ++near;
    }
  }
};

struct ScanConfig
{
  // Fewer valid points than this is an ERROR; <= 0 disables.
  int min_valid_points {100};
  // Valid points below point_drop_ratio x the recent median is a WARN; <= 0 disables.
  double point_drop_ratio {0.3};
  int median_window {50};
  // Range used to count near returns (dirt, hand or cover on the window).
  double near_range {0.5};
  // Share of valid points that are near returns; <= 0 disables.
  double blockage_warn_ratio {0.3};
  double blockage_error_ratio {0.7};
  double event_hold_sec {5.0};
};

class ScanMonitor
{
public:
  explicit ScanMonitor(const ScanConfig & config)
  : config_(config), events_(config.event_hold_sec) {}

  void onScan(double now, const ScanStats & stats)
  {
    last_ = stats;
    has_scan_ = true;
    const std::size_t valid = stats.valid();
    if (config_.min_valid_points > 0 &&
      valid < static_cast<std::size_t>(config_.min_valid_points))
    {
      events_.record(
        now, Level::kError, "HEALTH_SCAN_TOO_FEW_POINTS",
        std::to_string(valid) + " valid of " + std::to_string(stats.total) + " points");
    }
    if (config_.point_drop_ratio > 0.0 && history_.size() >= kMinHistory) {
      const double typical = median(std::vector<double>(history_.begin(), history_.end()));
      if (static_cast<double>(valid) < config_.point_drop_ratio * typical) {
        events_.record(
          now, Level::kWarn, "HEALTH_SCAN_POINT_DROP",
          std::to_string(valid) + " valid points vs typical " + formatDouble(typical, 0));
      }
    }
    history_.push_back(static_cast<double>(valid));
    while (history_.size() > static_cast<std::size_t>(std::max(config_.median_window, 1))) {
      history_.pop_front();
    }
    if (valid > 0) {
      const double near_ratio = static_cast<double>(stats.near) / static_cast<double>(valid);
      if (config_.blockage_error_ratio > 0.0 && near_ratio >= config_.blockage_error_ratio) {
        events_.record(
          now, Level::kError, "HEALTH_SCAN_BLOCKAGE",
          formatDouble(100.0 * near_ratio, 1) + "% of returns closer than " +
          formatDouble(config_.near_range, 2) + " m");
      } else if (config_.blockage_warn_ratio > 0.0 && near_ratio >= config_.blockage_warn_ratio) {
        events_.record(
          now, Level::kWarn, "HEALTH_SCAN_BLOCKAGE",
          formatDouble(100.0 * near_ratio, 1) + "% of returns closer than " +
          formatDouble(config_.near_range, 2) + " m");
      }
    }
  }

  // A cloud the shell could not read (e.g. no FLOAT32 x/y/z fields).
  void onUnreadableScan(double now, const std::string & detail)
  {
    events_.record(now, Level::kError, "HEALTH_SCAN_UNREADABLE", detail);
  }

  CheckStatus evaluate(double now) const
  {
    CheckStatus status;
    status.name = "lidar_scan";
    if (!has_scan_) {
      status.level = Level::kStale;
      status.message = "no scan received yet";
      events_.applyTo(status, now);
      return status;
    }
    events_.applyTo(status, now);
    const std::size_t valid = last_.valid();
    status.add("points", std::to_string(last_.total));
    status.add("valid_points", std::to_string(valid));
    status.add(
      "nonfinite_ratio", last_.total > 0 ?
      formatDouble(static_cast<double>(last_.nonfinite) / static_cast<double>(last_.total)) :
      std::string("n/a"));
    status.add(
      "near_ratio", valid > 0 ?
      formatDouble(static_cast<double>(last_.near) / static_cast<double>(valid)) :
      std::string("n/a"));
    if (!history_.empty()) {
      status.add(
        "median_valid_points",
        formatDouble(median(std::vector<double>(history_.begin(), history_.end())), 0));
    }
    return status;
  }

  const EventLatch & events() const {return events_;}

private:
  static constexpr std::size_t kMinHistory = 10;

  ScanConfig config_;
  EventLatch events_;
  bool has_scan_ {false};
  ScanStats last_;
  std::deque<double> history_;
};

// ---------------------------------------------------------------------------
// IMU content: non-finite, frozen (stuck-at) and saturated readings, plus a
// gyro buffer for the odometry rotation cross-check.
// ---------------------------------------------------------------------------

struct ImuSample
{
  double stamp {0.0};
  Eigen::Vector3d gyro {Eigen::Vector3d::Zero()};
  Eigen::Vector3d accel {Eigen::Vector3d::Zero()};
};

struct ImuConfig
{
  // This many consecutive bit-identical readings is an ERROR; <= 0 disables.
  int frozen_samples {50};
  // |component| at or above these is a WARN (clipped sensor); <= 0 disables.
  // Units are the driver's (some report acceleration in g).
  double accel_saturation {0.0};
  double gyro_saturation {0.0};
  // Gyro history kept for integration.
  double buffer_sec {10.0};
  // Integration needs samples within this of both interval ends and no gap
  // longer than max_sample_gap_sec inside.
  double coverage_tolerance_sec {0.05};
  double max_sample_gap_sec {0.1};
  double event_hold_sec {5.0};
};

class ImuMonitor
{
public:
  explicit ImuMonitor(const ImuConfig & config)
  : config_(config), events_(config.event_hold_sec) {}

  void onImu(double now, const ImuSample & sample)
  {
    if (!std::isfinite(sample.stamp) || !sample.gyro.allFinite() || !sample.accel.allFinite()) {
      events_.record(now, Level::kError, "HEALTH_IMU_NONFINITE", "non-finite IMU reading");
      return;
    }
    if (has_sample_ && sample.gyro == last_.gyro && sample.accel == last_.accel) {
      ++identical_streak_;
    } else {
      identical_streak_ = 0;
    }
    if (config_.frozen_samples > 0 && identical_streak_ >= config_.frozen_samples) {
      events_.record(
        now, Level::kError, "HEALTH_IMU_FROZEN",
        std::to_string(identical_streak_ + 1) + " identical consecutive readings");
    }
    if (config_.accel_saturation > 0.0 &&
      sample.accel.cwiseAbs().maxCoeff() >= config_.accel_saturation)
    {
      events_.record(
        now, Level::kWarn, "HEALTH_IMU_SATURATION",
        "acceleration component " + formatDouble(sample.accel.cwiseAbs().maxCoeff()) +
        " at the saturation limit");
    }
    if (config_.gyro_saturation > 0.0 &&
      sample.gyro.cwiseAbs().maxCoeff() >= config_.gyro_saturation)
    {
      events_.record(
        now, Level::kWarn, "HEALTH_IMU_SATURATION",
        "angular rate component " + formatDouble(sample.gyro.cwiseAbs().maxCoeff()) +
        " at the saturation limit");
    }
    last_ = sample;
    has_sample_ = true;
    if (!buffer_.empty() && sample.stamp <= buffer_.back().stamp) {
      // Time reset (bag loop) or reordering: restart the integration buffer.
      buffer_.clear();
    }
    buffer_.push_back(sample);
    while (!buffer_.empty() && buffer_.front().stamp < sample.stamp - config_.buffer_sec) {
      buffer_.pop_front();
    }
  }

  // Rotation angle [rad] of the gyro integrated over [t0, t1]; false when
  // the buffer does not cover the interval.
  bool integratedRotationAngle(double t0, double t1, double * angle) const
  {
    if (angle == nullptr || t1 <= t0 || buffer_.size() < 2) {
      return false;
    }
    const double tol = config_.coverage_tolerance_sec;
    if (buffer_.front().stamp > t0 + tol || buffer_.back().stamp < t1 - tol) {
      return false;
    }
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    auto apply = [&q](const Eigen::Vector3d & omega, double dt) {
        const Eigen::Vector3d phi = omega * dt;
        const double theta = phi.norm();
        if (theta < 1e-12) {
          return;
        }
        q = q * Eigen::Quaterniond(Eigen::AngleAxisd(theta, phi / theta));
      };
    if (t0 < buffer_.front().stamp) {
      apply(buffer_.front().gyro, buffer_.front().stamp - t0);
    }
    for (std::size_t i = 0; i + 1 < buffer_.size(); ++i) {
      const ImuSample & a = buffer_[i];
      const ImuSample & b = buffer_[i + 1];
      if (b.stamp <= t0) {
        continue;
      }
      if (a.stamp >= t1) {
        break;
      }
      if (b.stamp - a.stamp > config_.max_sample_gap_sec) {
        return false;
      }
      const double begin = std::max(t0, a.stamp);
      const double end = std::min(t1, b.stamp);
      if (end > begin) {
        apply(0.5 * (a.gyro + b.gyro), end - begin);
      }
    }
    if (t1 > buffer_.back().stamp) {
      apply(buffer_.back().gyro, t1 - buffer_.back().stamp);
    }
    *angle = rotationAngle(q);
    return true;
  }

  CheckStatus evaluate(double now) const
  {
    CheckStatus status;
    status.name = "imu_data";
    if (!has_sample_) {
      status.level = Level::kStale;
      status.message = "no IMU sample received yet";
      events_.applyTo(status, now);
      return status;
    }
    events_.applyTo(status, now);
    status.add("gyro_norm", formatDouble(last_.gyro.norm(), 4));
    status.add("accel_norm", formatDouble(last_.accel.norm(), 4));
    status.add("identical_streak", std::to_string(identical_streak_));
    status.add("buffered_samples", std::to_string(buffer_.size()));
    return status;
  }

  const EventLatch & events() const {return events_;}

private:
  ImuConfig config_;
  EventLatch events_;
  bool has_sample_ {false};
  ImuSample last_;
  int identical_streak_ {0};
  std::deque<ImuSample> buffer_;
};

// ---------------------------------------------------------------------------
// Odometry plausibility.
// ---------------------------------------------------------------------------

struct OdomSample
{
  double stamp {0.0};
  Eigen::Vector3d position {Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation {Eigen::Quaterniond::Identity()};
  // Row-major 6x6 pose covariance (x, y, z, roll, pitch, yaw); all zero = unknown.
  double covariance[36] = {0.0};
};

struct OdomConfig
{
  // Implied speed above this is an ERROR (LIO-SAM failureDetection uses 30 m/s).
  double max_linear_speed {30.0};
  // Implied acceleration above this is a WARN (a position jump); <= 0 disables.
  double max_linear_accel {50.0};
  // Implied angular rate above this is an ERROR; <= 0 disables.
  double max_angular_rate {10.0};
  // Error ellipse: scale x sqrt(largest eigenvalue of the x-y covariance).
  // <= 0 disables; all-zero covariances are skipped.
  double covariance_ellipse_scale {3.0};
  double covariance_warn_size {1.2};
  double covariance_error_size {1.5};
  // Sum over imu_mismatch_window_sec of |odometry rotation angle - gyro
  // rotation angle| per odometry step; <= 0 disables.
  double imu_mismatch_window_sec {1.0};
  double imu_mismatch_warn_rad {0.17};
  double imu_mismatch_error_rad {0.35};
  // Steps shorter than this are not used for rates (the stream check
  // reports stamp problems).
  double min_dt_sec {1e-3};
  double event_hold_sec {5.0};
};

class OdometryMonitor
{
public:
  explicit OdometryMonitor(const OdomConfig & config)
  : config_(config), events_(config.event_hold_sec) {}

  // imu may be null (no IMU configured).
  void onOdometry(double now, const OdomSample & sample, const ImuMonitor * imu)
  {
    if (!std::isfinite(sample.stamp) || !sample.position.allFinite() ||
      !sample.orientation.coeffs().allFinite())
    {
      events_.record(now, Level::kError, "HEALTH_ODOM_NONFINITE", "non-finite odometry pose");
      return;
    }
    const double qnorm = sample.orientation.norm();
    if (qnorm < 1e-6) {
      events_.record(now, Level::kError, "HEALTH_ODOM_NONFINITE", "zero quaternion");
      return;
    }
    if (std::abs(qnorm - 1.0) > 1e-2) {
      events_.record(
        now, Level::kWarn, "HEALTH_ODOM_QUATERNION_NORM",
        "quaternion norm " + formatDouble(qnorm, 4));
    }
    const Eigen::Quaterniond q = sample.orientation.normalized();
    checkCovariance(now, sample);
    ++count_;

    if (has_previous_) {
      const double dt = sample.stamp - previous_.stamp;
      if (dt > config_.min_dt_sec) {
        checkKinematics(now, sample, q, dt);
        checkImuRotation(now, sample, q, imu);
      } else {
        has_velocity_ = false;
      }
    }
    previous_ = sample;
    previous_.orientation = q;
    has_previous_ = true;
  }

  CheckStatus evaluate(double now) const
  {
    CheckStatus status;
    status.name = "odometry";
    if (count_ == 0) {
      status.level = Level::kStale;
      status.message = "no odometry received yet";
      events_.applyTo(status, now);
      return status;
    }
    events_.applyTo(status, now);
    status.add("linear_speed_mps", formatDouble(last_speed_));
    status.add("angular_rate_radps", formatDouble(last_angular_rate_));
    if (last_ellipse_ >= 0.0) {
      status.add("covariance_ellipse_m", formatDouble(last_ellipse_));
    }
    if (config_.imu_mismatch_window_sec > 0.0) {
      status.add(
        "imu_rotation_mismatch_rad",
        imu_steps_checked_ > 0 ? formatDouble(windowMismatch(), 4) : std::string("n/a"));
      status.add("imu_checked_steps", std::to_string(imu_steps_checked_));
      status.add("imu_uncovered_steps", std::to_string(imu_steps_uncovered_));
    }
    return status;
  }

  const EventLatch & events() const {return events_;}
  std::uint64_t imuStepsChecked() const {return imu_steps_checked_;}
  std::uint64_t imuStepsUncovered() const {return imu_steps_uncovered_;}

private:
  struct MismatchEntry
  {
    double stamp;
    double error;
  };

  void checkCovariance(double now, const OdomSample & sample)
  {
    if (config_.covariance_ellipse_scale <= 0.0) {
      return;
    }
    const double cxx = sample.covariance[0];
    const double cxy = sample.covariance[1];
    const double cyx = sample.covariance[6];
    const double cyy = sample.covariance[7];
    if (!std::isfinite(cxx) || !std::isfinite(cxy) || !std::isfinite(cyx) ||
      !std::isfinite(cyy))
    {
      events_.record(now, Level::kWarn, "HEALTH_ODOM_COVARIANCE", "non-finite pose covariance");
      return;
    }
    if (cxx == 0.0 && cxy == 0.0 && cyx == 0.0 && cyy == 0.0) {
      return;
    }
    Eigen::Matrix2d xy;
    xy << cxx, 0.5 * (cxy + cyx), 0.5 * (cxy + cyx), cyy;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(xy);
    const double largest = std::max(solver.eigenvalues().maxCoeff(), 0.0);
    last_ellipse_ = config_.covariance_ellipse_scale * std::sqrt(largest);
    const bool error =
      config_.covariance_error_size > 0.0 && last_ellipse_ >= config_.covariance_error_size;
    const bool warn =
      config_.covariance_warn_size > 0.0 && last_ellipse_ >= config_.covariance_warn_size;
    if (error) {
      events_.record(
        now, Level::kError, "HEALTH_ODOM_COVARIANCE",
        "error ellipse " + formatDouble(last_ellipse_) + " m");
    } else if (warn) {
      events_.record(
        now, Level::kWarn, "HEALTH_ODOM_COVARIANCE",
        "error ellipse " + formatDouble(last_ellipse_) + " m");
    }
  }

  void checkKinematics(
    double now, const OdomSample & sample, const Eigen::Quaterniond & q, double dt)
  {
    const Eigen::Vector3d velocity = (sample.position - previous_.position) / dt;
    last_speed_ = velocity.norm();
    if (config_.max_linear_speed > 0.0 && last_speed_ > config_.max_linear_speed) {
      events_.record(
        now, Level::kError, "HEALTH_ODOM_SPEED_LIMIT",
        "implied speed " + formatDouble(last_speed_, 2) + " m/s over " + formatDouble(dt) +
        " s");
    }
    if (config_.max_linear_accel > 0.0 && has_velocity_) {
      const double accel = (velocity - previous_velocity_).norm() / dt;
      if (accel > config_.max_linear_accel) {
        events_.record(
          now, Level::kWarn, "HEALTH_ODOM_ACCEL_JUMP",
          "implied acceleration " + formatDouble(accel, 1) + " m/s^2");
      }
    }
    previous_velocity_ = velocity;
    has_velocity_ = true;
    const double angle = rotationAngle(previous_.orientation.conjugate() * q);
    last_angular_rate_ = angle / dt;
    if (config_.max_angular_rate > 0.0 && last_angular_rate_ > config_.max_angular_rate) {
      events_.record(
        now, Level::kError, "HEALTH_ODOM_ANGULAR_RATE",
        "implied angular rate " + formatDouble(last_angular_rate_, 2) + " rad/s");
    }
  }

  void checkImuRotation(
    double now, const OdomSample & sample, const Eigen::Quaterniond & q,
    const ImuMonitor * imu)
  {
    if (imu == nullptr || config_.imu_mismatch_window_sec <= 0.0) {
      return;
    }
    double imu_angle = 0.0;
    if (!imu->integratedRotationAngle(previous_.stamp, sample.stamp, &imu_angle)) {
      ++imu_steps_uncovered_;
      return;
    }
    ++imu_steps_checked_;
    const double odom_angle = rotationAngle(previous_.orientation.conjugate() * q);
    mismatch_.push_back(MismatchEntry{sample.stamp, std::abs(odom_angle - imu_angle)});
    while (!mismatch_.empty() &&
      (mismatch_.front().stamp <= sample.stamp - config_.imu_mismatch_window_sec ||
      mismatch_.front().stamp > sample.stamp))
    {
      mismatch_.pop_front();
    }
    const double total = windowMismatch();
    const std::string detail = "odometry and gyro rotation differ by " +
      formatDouble(total, 3) + " rad over " + formatDouble(config_.imu_mismatch_window_sec, 2) +
      " s";
    if (config_.imu_mismatch_error_rad > 0.0 && total >= config_.imu_mismatch_error_rad) {
      events_.record(now, Level::kError, "HEALTH_ODOM_IMU_ROTATION_MISMATCH", detail);
    } else if (config_.imu_mismatch_warn_rad > 0.0 && total >= config_.imu_mismatch_warn_rad) {
      events_.record(now, Level::kWarn, "HEALTH_ODOM_IMU_ROTATION_MISMATCH", detail);
    }
  }

  double windowMismatch() const
  {
    double total = 0.0;
    for (const auto & entry : mismatch_) {
      total += entry.error;
    }
    return total;
  }

  OdomConfig config_;
  EventLatch events_;
  std::uint64_t count_ {0};
  bool has_previous_ {false};
  OdomSample previous_;
  bool has_velocity_ {false};
  Eigen::Vector3d previous_velocity_ {Eigen::Vector3d::Zero()};
  double last_speed_ {0.0};
  double last_angular_rate_ {0.0};
  double last_ellipse_ {-1.0};
  std::deque<MismatchEntry> mismatch_;
  std::uint64_t imu_steps_checked_ {0};
  std::uint64_t imu_steps_uncovered_ {0};
};

// ---------------------------------------------------------------------------
// Sector consistency (RKO-LIO's point_to_plane_diagnostics, topic
// rko_lio/sector_consistency): per scan, how far apart the translation corrections of the
// scan's azimuth sectors are, in metres along the directions both observe. A moving object
// that fills part of the scan (a truck alongside) pulls its sector one way and the static
// scene another. The check reads the median over window_sec, so single scans do not raise it.
// It warns early in such a slip, not during its bulk, and does not measure the error. See
// docs/research/truck-alongside-simulation-2026-12.md.

struct SectorConfig
{
  double window_sec {1.0};
  // Median over the window [m]; 0 turns the level off. 0.12 m: both simulated trucks reach
  // 0.18 m; HILTI exp01/exp07 and GEODE tunnel4_gamma stay at or below 0.077 m.
  double warn_m {0.12};
  double error_m {0.0};
  // Fewer samples in the window than this: no judgement yet.
  int min_samples {3};
  double event_hold_sec {5.0};
};

class SectorConsistencyMonitor
{
public:
  explicit SectorConsistencyMonitor(const SectorConfig & config)
  : config_(config), events_(config.event_hold_sec) {}

  // `sector`: the sector that disagrees most (-1: none could be compared).
  void onSample(double now, double stamp, double disagreement, int sector)
  {
    if (!std::isfinite(disagreement) || !std::isfinite(stamp)) {
      return;
    }
    if (!window_.empty() && stamp < window_.back().first) {
      window_.clear();  // time went back (a bag restarted): start over
    }
    window_.emplace_back(stamp, disagreement);
    while (!window_.empty() && window_.front().first < stamp - config_.window_sec) {
      window_.pop_front();
    }
    ++count_;
    last_ = disagreement;
    last_sector_ = sector;
    const Level level = currentLevel();
    if (severity(level) > severity(previous_level_)) {
      // Counted once per rise; evaluate() applies the live level and the hold.
      events_.record(now, level, "HEALTH_SECTOR_DISAGREEMENT", detail());
    }
    if (level != Level::kOk) {
      if (now - last_raised_time_ > config_.event_hold_sec ||
        severity(level) >= severity(held_level_))
      {
        held_level_ = level;
        held_detail_ = detail();
      }
      last_raised_time_ = now;
    }
    previous_level_ = level;
  }

  CheckStatus evaluate(double now) const
  {
    CheckStatus status;
    status.name = "sector_consistency";
    if (count_ == 0) {
      // Not stale: RKO-LIO publishes it only with point_to_plane_diagnostics, which the
      // launch file cannot always tell (a parameter file may set it).
      status.message = "no sector consistency received (RKO-LIO needs point_to_plane_diagnostics)";
      return status;
    }
    for (const auto & entry : events_.counts()) {
      status.add("events." + entry.first, std::to_string(entry.second));
    }
    const Level level = currentLevel();
    if (level != Level::kOk) {
      status.escalate(level, "HEALTH_SECTOR_DISAGREEMENT: " + detail());
    } else if (held_level_ != Level::kOk && now - last_raised_time_ <= config_.event_hold_sec) {
      // Kept for event_hold_sec after the last scan that raised it.
      status.escalate(held_level_, "HEALTH_SECTOR_DISAGREEMENT: " + held_detail_);
    }
    status.add("median_m", formatDouble(windowMedian(), 3));
    status.add("last_m", formatDouble(last_, 3));
    status.add("last_sector", std::to_string(last_sector_));
    status.add("samples", std::to_string(count_));
    return status;
  }

  const EventLatch & events() const {return events_;}

private:
  double windowMedian() const
  {
    std::vector<double> values;
    values.reserve(window_.size());
    for (const auto & entry : window_) {
      values.push_back(entry.second);
    }
    if (values.empty()) {
      return 0.0;
    }
    // The mean of the two middle values for an even count: median() takes the upper one, so
    // two spikes among four scans would read as the median.
    std::sort(values.begin(), values.end());
    const std::size_t mid = values.size() / 2;
    return values.size() % 2 == 1 ? values[mid] : 0.5 * (values[mid - 1] + values[mid]);
  }

  Level currentLevel() const
  {
    if (static_cast<int>(window_.size()) < config_.min_samples) {
      return Level::kOk;
    }
    const double value = windowMedian();
    if (config_.error_m > 0.0 && value >= config_.error_m) {
      return Level::kError;
    }
    if (config_.warn_m > 0.0 && value >= config_.warn_m) {
      return Level::kWarn;
    }
    return Level::kOk;
  }

  std::string detail() const
  {
    return "scan sectors disagree by " + formatDouble(windowMedian(), 3) + " m (median over " +
           formatDouble(config_.window_sec, 2) + " s; last sector " +
           std::to_string(last_sector_) + "): a moving object may be pulling the registration";
  }

  SectorConfig config_;
  EventLatch events_;
  std::deque<std::pair<double, double>> window_;  // (stamp, disagreement)
  std::uint64_t count_ {0};
  double last_ {0.0};
  int last_sector_ {-1};
  Level previous_level_ {Level::kOk};
  Level held_level_ {Level::kOk};
  std::string held_detail_;
  double last_raised_time_ {-1e300};
};

// Worst level over all checks, naming every check that is not OK.
inline CheckStatus summarize(const std::vector<CheckStatus> & checks)
{
  CheckStatus summary;
  summary.name = "summary";
  std::string problems;
  for (const auto & check : checks) {
    if (severity(check.level) > severity(summary.level)) {
      summary.level = check.level;
    }
    if (check.level != Level::kOk) {
      if (!problems.empty()) {
        problems += ", ";
      }
      problems += check.name + "=" + levelName(check.level);
    }
    summary.add(check.name, levelName(check.level));
  }
  summary.message = problems.empty() ? std::string("all checks OK") : problems;
  return summary;
}

}  // namespace health
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__SLAM_HEALTH_MONITOR_HPP_
