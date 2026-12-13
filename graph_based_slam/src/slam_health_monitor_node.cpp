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

// ROS 2 shell around graph_based_slam/slam_health_monitor.hpp: subscribes to
// the LiDAR, IMU and odometry topics of a running SLAM system (and RKO-LIO's
// sector consistency) and publishes
// the health checks on /diagnostics (diagnostic_msgs/DiagnosticArray).  It
// only observes; it never changes the SLAM pipeline.  An empty topic
// parameter turns that input off.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "graph_based_slam/slam_health_monitor.hpp"

namespace graphslam
{
namespace health
{

class SlamHealthMonitorNode : public rclcpp::Node
{
public:
  explicit SlamHealthMonitorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("slam_health_monitor", options)
  {
    const double event_hold_sec = declare_parameter("event_hold_sec", 5.0);
    hardware_id_ = declare_parameter("hardware_id", std::string("lidarslam"));
    const double period_sec = declare_parameter("diagnostics_period_sec", 0.5);
    const std::string lidar_topic = declare_parameter("lidar_topic", std::string(""));
    const std::string imu_topic = declare_parameter("imu_topic", std::string(""));
    const std::string odom_topic = declare_parameter("odom_topic", std::string(""));
    const std::string sector_topic = declare_parameter("sector_topic", std::string(""));

    if (!lidar_topic.empty()) {
      StreamConfig stream = declareStream("lidar", 1.0, 5.0, 3.0, event_hold_sec);
      ScanConfig scan;
      scan.min_valid_points = static_cast<int>(
        declare_parameter("lidar.min_valid_points", scan.min_valid_points));
      scan.point_drop_ratio = declare_parameter("lidar.point_drop_ratio", scan.point_drop_ratio);
      scan.near_range = declare_parameter("lidar.near_range", scan.near_range);
      scan.blockage_warn_ratio =
        declare_parameter("lidar.blockage_warn_ratio", scan.blockage_warn_ratio);
      scan.blockage_error_ratio =
        declare_parameter("lidar.blockage_error_ratio", scan.blockage_error_ratio);
      scan.event_hold_sec = event_hold_sec;
      near_range_ = scan.near_range;
      lidar_stream_ = std::make_unique<StreamMonitor>("lidar_stream", stream);
      scan_ = std::make_unique<ScanMonitor>(scan);
      lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onCloud(*msg);});
    }
    if (!imu_topic.empty()) {
      StreamConfig stream = declareStream("imu", 0.5, 50.0, 5.0, event_hold_sec);
      ImuConfig imu;
      imu.frozen_samples =
        static_cast<int>(declare_parameter("imu.frozen_samples", imu.frozen_samples));
      imu.accel_saturation = declare_parameter("imu.accel_saturation", imu.accel_saturation);
      imu.gyro_saturation = declare_parameter("imu.gyro_saturation", imu.gyro_saturation);
      imu.event_hold_sec = event_hold_sec;
      imu_stream_ = std::make_unique<StreamMonitor>("imu_stream", stream);
      imu_ = std::make_unique<ImuMonitor>(imu);
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS().keep_last(200),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {onImu(*msg);});
    }
    if (!odom_topic.empty()) {
      StreamConfig stream = declareStream("odom", 1.0, 5.0, 3.0, event_hold_sec);
      OdomConfig odom;
      odom.max_linear_speed = declare_parameter("odom.max_linear_speed", odom.max_linear_speed);
      odom.max_linear_accel = declare_parameter("odom.max_linear_accel", odom.max_linear_accel);
      odom.max_angular_rate = declare_parameter("odom.max_angular_rate", odom.max_angular_rate);
      odom.covariance_ellipse_scale =
        declare_parameter("odom.covariance_ellipse_scale", odom.covariance_ellipse_scale);
      odom.covariance_warn_size =
        declare_parameter("odom.covariance_warn_size", odom.covariance_warn_size);
      odom.covariance_error_size =
        declare_parameter("odom.covariance_error_size", odom.covariance_error_size);
      odom.imu_mismatch_window_sec =
        declare_parameter("odom.imu_mismatch_window_sec", odom.imu_mismatch_window_sec);
      odom.imu_mismatch_warn_rad =
        declare_parameter("odom.imu_mismatch_warn_rad", odom.imu_mismatch_warn_rad);
      odom.imu_mismatch_error_rad =
        declare_parameter("odom.imu_mismatch_error_rad", odom.imu_mismatch_error_rad);
      odom.event_hold_sec = event_hold_sec;
      odom_stream_ = std::make_unique<StreamMonitor>("odom_stream", stream);
      odom_ = std::make_unique<OdometryMonitor>(odom);
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::SensorDataQoS().keep_last(50),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {onOdometry(*msg);});
    }
    if (!sector_topic.empty()) {
      SectorConfig sector;
      sector.window_sec = declare_parameter("sector.window_sec", sector.window_sec);
      sector.warn_m = declare_parameter("sector.warn_m", sector.warn_m);
      sector.error_m = declare_parameter("sector.error_m", sector.error_m);
      sector.min_samples =
        static_cast<int>(declare_parameter("sector.min_samples", sector.min_samples));
      sector.event_hold_sec = event_hold_sec;
      sector_ = std::make_unique<SectorConsistencyMonitor>(sector);
      sector_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
        sector_topic, rclcpp::SensorDataQoS().keep_last(50),
        [this](geometry_msgs::msg::Vector3Stamped::ConstSharedPtr msg) {
          sector_->onSample(
            nowSec(), stampSec(msg->header.stamp), msg->vector.x,
            static_cast<int>(std::lround(msg->vector.y)));
        });
    }
    if (lidar_topic.empty() && imu_topic.empty() && odom_topic.empty() && sector_topic.empty()) {
      RCLCPP_WARN(
        get_logger(),
        "lidar_topic, imu_topic, odom_topic and sector_topic are all empty: nothing to monitor");
    }

    diagnostics_pub_ =
      create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    timer_ = rclcpp::create_timer(
      this, get_clock(),
      rclcpp::Duration::from_seconds(period_sec > 0.0 ? period_sec : 0.5),
      [this]() {publishDiagnostics();});
    RCLCPP_INFO(
      get_logger(), "monitoring lidar='%s' imu='%s' odom='%s' sector='%s' -> /diagnostics",
      lidar_topic.c_str(), imu_topic.c_str(), odom_topic.c_str(), sector_topic.c_str());
  }

  ~SlamHealthMonitorNode() override
  {
    // Event totals of the whole run, e.g. for an offline run's log.
    std::string totals;
    auto append = [&totals](const char * check, const EventLatch & events) {
        for (const auto & entry : events.counts()) {
          totals += std::string(" ") + check + "." + entry.first + "=" +
            std::to_string(entry.second);
        }
      };
    if (lidar_stream_) {append("lidar_stream", lidar_stream_->events());}
    if (scan_) {append("lidar_scan", scan_->events());}
    if (imu_stream_) {append("imu_stream", imu_stream_->events());}
    if (imu_) {append("imu_data", imu_->events());}
    if (odom_stream_) {append("odom_stream", odom_stream_->events());}
    if (odom_) {append("odometry", odom_->events());}
    if (sector_) {append("sector_consistency", sector_->events());}
    RCLCPP_INFO(
      get_logger(), "health events over the run:%s",
      totals.empty() ? " none" : totals.c_str());
  }

private:
  StreamConfig declareStream(
    const std::string & prefix, double timeout_sec, double min_rate_hz,
    double gap_factor, double event_hold_sec)
  {
    StreamConfig stream;
    stream.timeout_sec = declare_parameter(prefix + ".timeout_sec", timeout_sec);
    stream.min_rate_hz = declare_parameter(prefix + ".min_rate_hz", min_rate_hz);
    stream.gap_factor = declare_parameter(prefix + ".gap_factor", gap_factor);
    stream.max_latency_sec = declare_parameter(prefix + ".max_latency_sec", 0.0);
    stream.event_hold_sec = event_hold_sec;
    return stream;
  }

  double nowSec() {return now().seconds();}

  static double stampSec(const builtin_interfaces::msg::Time & stamp)
  {
    return static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
  }

  void onCloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    const double now_sec = nowSec();
    lidar_stream_->onMessage(stampSec(msg.header.stamp), now_sec);
    for (const char * name : {"x", "y", "z"}) {
      bool found = false;
      for (const auto & field : msg.fields) {
        if (field.name == name && field.datatype == sensor_msgs::msg::PointField::FLOAT32) {
          found = true;
        }
      }
      if (!found) {
        scan_->onUnreadableScan(now_sec, std::string("no FLOAT32 '") + name + "' field");
        return;
      }
    }
    const std::size_t expected = static_cast<std::size_t>(msg.width) * msg.height;
    if (msg.data.size() < expected * msg.point_step) {
      scan_->onUnreadableScan(now_sec, "data shorter than width x height x point_step");
      return;
    }
    ScanStats stats;
    sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(msg, "z");
    for (std::size_t i = 0; i < expected; ++i, ++x, ++y, ++z) {
      stats.addPoint(*x, *y, *z, near_range_);
    }
    scan_->onScan(now_sec, stats);
  }

  void onImu(const sensor_msgs::msg::Imu & msg)
  {
    const double now_sec = nowSec();
    const double stamp = stampSec(msg.header.stamp);
    imu_stream_->onMessage(stamp, now_sec);
    ImuSample sample;
    sample.stamp = stamp;
    sample.gyro = Eigen::Vector3d(
      msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z);
    sample.accel = Eigen::Vector3d(
      msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z);
    imu_->onImu(now_sec, sample);
  }

  void onOdometry(const nav_msgs::msg::Odometry & msg)
  {
    const double now_sec = nowSec();
    const double stamp = stampSec(msg.header.stamp);
    odom_stream_->onMessage(stamp, now_sec);
    OdomSample sample;
    sample.stamp = stamp;
    const auto & pose = msg.pose.pose;
    sample.position = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
    sample.orientation = Eigen::Quaterniond(
      pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    for (std::size_t i = 0; i < 36; ++i) {
      sample.covariance[i] = msg.pose.covariance[i];
    }
    odom_->onOdometry(now_sec, sample, imu_.get());
  }

  void publishDiagnostics()
  {
    const double now_sec = nowSec();
    std::vector<CheckStatus> checks;
    if (lidar_stream_) {checks.push_back(lidar_stream_->evaluate(now_sec));}
    if (scan_) {checks.push_back(scan_->evaluate(now_sec));}
    if (imu_stream_) {checks.push_back(imu_stream_->evaluate(now_sec));}
    if (imu_) {checks.push_back(imu_->evaluate(now_sec));}
    if (odom_stream_) {checks.push_back(odom_stream_->evaluate(now_sec));}
    if (odom_) {checks.push_back(odom_->evaluate(now_sec));}
    if (sector_) {checks.push_back(sector_->evaluate(now_sec));}
    checks.insert(checks.begin(), summarize(checks));

    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    for (const auto & check : checks) {
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.level = static_cast<std::uint8_t>(check.level);
      status.name = std::string(get_name()) + ": " + check.name;
      status.message = check.message;
      status.hardware_id = hardware_id_;
      for (const auto & kv : check.values) {
        diagnostic_msgs::msg::KeyValue entry;
        entry.key = kv.first;
        entry.value = kv.second;
        status.values.push_back(entry);
      }
      array.status.push_back(status);
      logTransition(check);
    }
    diagnostics_pub_->publish(array);
  }

  // Log each level change once, so an unattended or offline run keeps a
  // record in its log of what went wrong and when it recovered.
  void logTransition(const CheckStatus & check)
  {
    if (check.name == "summary") {
      return;
    }
    auto it = last_levels_.find(check.name);
    const Level previous = it == last_levels_.end() ? Level::kStale : it->second;
    last_levels_[check.name] = check.level;
    if (it != last_levels_.end() && previous == check.level) {
      return;
    }
    switch (check.level) {
      case Level::kError:
        RCLCPP_ERROR(get_logger(), "[%s] ERROR %s", check.name.c_str(), check.message.c_str());
        break;
      case Level::kWarn:
        RCLCPP_WARN(get_logger(), "[%s] WARN %s", check.name.c_str(), check.message.c_str());
        break;
      case Level::kOk:
        if (previous == Level::kWarn || previous == Level::kError) {
          RCLCPP_INFO(get_logger(), "[%s] OK again", check.name.c_str());
        }
        break;
      case Level::kStale:
        break;
    }
  }

  std::string hardware_id_;
  double near_range_ {0.5};
  std::unique_ptr<StreamMonitor> lidar_stream_;
  std::unique_ptr<ScanMonitor> scan_;
  std::unique_ptr<StreamMonitor> imu_stream_;
  std::unique_ptr<ImuMonitor> imu_;
  std::unique_ptr<StreamMonitor> odom_stream_;
  std::unique_ptr<OdometryMonitor> odom_;
  std::unique_ptr<SectorConsistencyMonitor> sector_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr sector_sub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::map<std::string, Level> last_levels_;
};

}  // namespace health
}  // namespace graphslam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<graphslam::health::SlamHealthMonitorNode>(options);
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
