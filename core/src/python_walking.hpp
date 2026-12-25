// Copyright 2026 lidarslam_ros2 contributors.
// SPDX-License-Identifier: BSD-2-Clause
#ifndef LIDARSLAM_CORE__PYTHON_WALKING_HPP_
#define LIDARSLAM_CORE__PYTHON_WALKING_HPP_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "graph_based_slam/walking_objects.hpp"
#include "lidarslam_core/sensor_messages.hpp"

namespace lidarslam_core
{

// Takes the points of walking things out of the scans on their way to the odometry. The pose of a
// scan is not known yet then: it is extrapolated from the odometry's last two.
class WalkingFilter
{
public:
  using Pose = std::array<double, 7>;  // x y z qx qy qz qw

  WalkingFilter(
    const Pose & base_from_sensor, const graphslam::walking_objects::Config & config,
    double odometry_min_range)
  : base_from_sensor_(isometry(base_from_sensor)), objects_(config),
    odometry_min_range_(odometry_min_range) {}

  // The odometry's pose of its base frame at a time [ns].
  void addPose(std::int64_t time_ns, const Pose & pose)
  {
    if (poses_ > 0 && time_ns <= time_ns_) {
      return;
    }
    before_ = last_;
    before_ns_ = time_ns_;
    last_ = isometry(pose) * base_from_sensor_;
    time_ns_ = time_ns;
    ++poses_;
  }

  // Returns the scan with the points on walking things made invalid (NaN), and those points
  // (sensor frame).
  std::pair<PackedCloud, std::vector<Eigen::Vector3f>> remove(const PackedCloud & cloud)
  {
    std::vector<Eigen::Vector3f> removed;
    if (poses_ < 2) {
      return {cloud, std::move(removed)};
    }
    const std::int64_t stamp_ns =
      static_cast<std::int64_t>(cloud.header.stamp.sec) * 1000000000LL + cloud.header.stamp.nanosec;
    const std::vector<Eigen::Vector3f> points = positions(cloud);
    // Far ahead of the last pose the extrapolation says nothing: at most two of its steps.
    const double step = static_cast<double>(time_ns_ - before_ns_);
    const double ahead =
      std::clamp(static_cast<double>(stamp_ns - time_ns_) / step, 0.0, 2.0);
    const Eigen::Isometry3d motion = before_.inverse() * last_;
    Eigen::Isometry3d change = Eigen::Isometry3d::Identity();
    change.translation() = ahead * motion.translation();
    const Eigen::AngleAxisd turn(motion.rotation());
    change.linear() = Eigen::AngleAxisd(ahead * turn.angle(), turn.axis()).toRotationMatrix();
    std::vector<std::size_t> walking = objects_.observe(1e-9 * stamp_ns, last_ * change, points);
    // The odometry leaves out what is closer than its min_range anyway.
    walking.erase(
      std::remove_if(
        walking.begin(), walking.end(), [&](std::size_t i) {
          return points[i].norm() <= odometry_min_range_;
        }), walking.end());
    if (walking.empty()) {
      return {cloud, std::move(removed)};
    }
    // Made invalid rather than taken out: a scan whose first points are gone no longer starts at
    // its header's time, which the odometry refuses.
    PackedCloud rest = cloud;
    rest.is_dense = false;
    removed.reserve(walking.size());
    for (const std::size_t i : walking) {
      removed.push_back(points[i]);
      std::uint8_t * p = rest.data.data() + (at(cloud, i) - cloud.data.data());
      for (const PointField & field : cloud.fields) {
        if (field.name != "x" && field.name != "y" && field.name != "z") {
          continue;
        }
        if (field.datatype == PointField::FLOAT64) {
          const double nan = std::numeric_limits<double>::quiet_NaN();
          std::memcpy(p + field.offset, &nan, sizeof(nan));
        } else {
          const float nan = std::numeric_limits<float>::quiet_NaN();
          std::memcpy(p + field.offset, &nan, sizeof(nan));
        }
      }
    }
    return {std::move(rest), std::move(removed)};
  }

private:
  static Eigen::Isometry3d isometry(const Pose & p)
  {
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.translation() = Eigen::Vector3d(p[0], p[1], p[2]);
    out.linear() = Eigen::Quaterniond(p[6], p[3], p[4], p[5]).normalized().toRotationMatrix();
    return out;
  }

  static const std::uint8_t * at(const PackedCloud & cloud, std::size_t i)
  {
    return cloud.data.data() + (i / cloud.width) * cloud.row_step +
           (i % cloud.width) * cloud.point_step;
  }

  static std::vector<Eigen::Vector3f> positions(const PackedCloud & cloud)
  {
    if (cloud.is_bigendian) {
      throw std::invalid_argument("big-endian PointCloud2 is not supported");
    }
    if (cloud.data.size() < static_cast<std::size_t>(cloud.row_step) * cloud.height ||
      static_cast<std::size_t>(cloud.point_step) * cloud.width > cloud.row_step)
    {
      throw std::invalid_argument("PointCloud2 layout does not fit its data");
    }
    std::vector<Eigen::Vector3f> out(static_cast<std::size_t>(cloud.width) * cloud.height);
    const std::array<std::string, 3> names{"x", "y", "z"};
    for (int axis = 0; axis < 3; ++axis) {
      const auto field = std::find_if(
        cloud.fields.begin(), cloud.fields.end(), [&](const PointField & f) {
          return f.name == names[axis];
        });
      const bool wide = field != cloud.fields.end() && field->datatype == PointField::FLOAT64;
      if (field == cloud.fields.end() || (!wide && field->datatype != PointField::FLOAT32) ||
        field->offset + (wide ? 8U : 4U) > cloud.point_step)
      {
        throw std::invalid_argument("a scan needs x, y and z as float32 or float64");
      }
      for (std::size_t i = 0; i < out.size(); ++i) {
        const std::uint8_t * p = at(cloud, i) + field->offset;
        if (wide) {
          double value;
          std::memcpy(&value, p, sizeof(value));
          out[i][axis] = static_cast<float>(value);
        } else {
          std::memcpy(&out[i][axis], p, sizeof(float));
        }
      }
    }
    return out;
  }

  Eigen::Isometry3d base_from_sensor_;
  graphslam::walking_objects::WalkingObjects objects_;
  double odometry_min_range_;
  Eigen::Isometry3d before_ {Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d last_ {Eigen::Isometry3d::Identity()};
  std::int64_t before_ns_ {0};
  std::int64_t time_ns_ {0};
  std::size_t poses_ {0};
};

}  // namespace lidarslam_core

#endif  // LIDARSLAM_CORE__PYTHON_WALKING_HPP_
