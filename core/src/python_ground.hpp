// Copyright 2026 lidarslam_ros2 contributors.
// SPDX-License-Identifier: BSD-2-Clause
#ifndef LIDARSLAM_CORE__PYTHON_GROUND_HPP_
#define LIDARSLAM_CORE__PYTHON_GROUND_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace lidarslam_core
{
using GroundPoint = std::array<float, 3>;

// The height of the lowest point in each column of the site; the points are not held. Ground is
// what lies within a band above the lowest point of its column (lidarslam.height_check).
class LowestPoints
{
public:
  LowestPoints(double column, double band)
  : column_(column), band_(band)
  {
    if (!(column > 0.0)) {
      throw std::invalid_argument("expected a column width above zero");
    }
  }

  // Whether the point is ground, given all points so far and this one.
  bool add(const GroundPoint & point)
  {
    const auto entry = low_.emplace(columnOf(point), point[2]).first;
    entry->second = std::min(entry->second, point[2]);
    return isGround(point, entry->second);
  }

  // Whether a point that was added is ground.
  bool ground(const GroundPoint & point) const
  {
    return isGround(point, low_.at(columnOf(point)));
  }

  std::size_t size() const {return low_.size();}

private:
  std::int64_t columnOf(const GroundPoint & point) const
  {
    const auto x = static_cast<std::int64_t>(std::floor(point[0] / column_));
    const auto y = static_cast<std::int64_t>(std::floor(point[1] / column_));
    return x * (std::int64_t{1} << 32) + y;
  }

  bool isGround(const GroundPoint & point, float low) const {return point[2] < low + band_;}

  double column_, band_;
  std::unordered_map<std::int64_t, float> low_;
};

// The ground among points that arrive in pieces, and the height differences of other points to
// it. A point above the ground of what has arrived is above the ground of everything, so little
// more than the ground is held: 12 bytes a point.
class GroundPoints
{
public:
  GroundPoints(double column, double band)
  : lowest_(column, band) {}

  void add(const GroundPoint & point)
  {
    if (indexed_) {
      throw std::logic_error("the ground points are already indexed");
    }
    if (lowest_.add(point)) {
      points_.push_back(point);
      if (points_.size() > limit_) {
        prune();
        limit_ = std::max(limit_, 2U * points_.size());
      }
    }
  }

  // Sorts the points into square cells. No points can be added afterwards.
  void index(double radius)
  {
    if (indexed_) {
      throw std::logic_error("the ground points are already indexed");
    }
    if (!(radius > 0.0)) {
      throw std::invalid_argument("expected a radius above zero");
    }
    prune();
    lowest_ = LowestPoints(1.0, 0.0);
    indexed_ = true;
    radius_ = radius;
    if (points_.empty()) {
      return;
    }
    std::array<double, 2> high{};
    for (std::size_t axis = 0; axis < 2; ++axis) {
      const auto range = std::minmax_element(points_.begin(), points_.end(),
          [axis](const GroundPoint & a, const GroundPoint & b) {return a[axis] < b[axis];});
      low_[axis] = (*range.first)[axis];
      high[axis] = (*range.second)[axis];
    }
    // At most 4 cells a point: 16 bytes.
    const double most = std::max(65536.0, 4.0 * static_cast<double>(points_.size()));
    for (cell_ = 2.0 * radius; ; cell_ *= 2.0) {
      const double x = std::floor((high[0] - low_[0]) / cell_) + 1.0;
      const double y = std::floor((high[1] - low_[1]) / cell_) + 1.0;
      if (x * y <= most) {
        size_ = {static_cast<std::int64_t>(x), static_cast<std::int64_t>(y)};
        break;
      }
    }
    std::sort(points_.begin(), points_.end(),
      [this](const GroundPoint & a, const GroundPoint & b) {return cellOf(a) < cellOf(b);});
    starts_.assign(static_cast<std::size_t>(size_[0] * size_[1]) + 1U, 0U);
    for (const auto & point : points_) {
      ++starts_[cellOf(point) + 1U];
    }
    for (std::size_t i = 1; i < starts_.size(); ++i) {
      starts_[i] += starts_[i - 1U];
    }
  }

  std::size_t size() const {return points_.size();}

  // Of the ground points within the radius across (the nearest `neighbours`), the height
  // difference of the point to the one nearest in height; NaN without any, or from `level_gap` on.
  double difference(
    const std::array<double, 3> & point, std::size_t neighbours, double level_gap)
  {
    if (!indexed_) {
      throw std::logic_error("the ground points are not indexed");
    }
    constexpr double none = std::numeric_limits<double>::quiet_NaN();
    if (points_.empty()) {
      return none;
    }
    std::array<std::int64_t, 2> first, last;
    for (std::size_t axis = 0; axis < 2; ++axis) {
      const double from = std::floor((point[axis] - radius_ - low_[axis]) / cell_);
      const double to = std::floor((point[axis] + radius_ - low_[axis]) / cell_);
      if (!(to >= 0.0) || !(from < static_cast<double>(size_[axis]))) {
        return none;
      }
      first[axis] = static_cast<std::int64_t>(std::max(from, 0.0));
      last[axis] = static_cast<std::int64_t>(
        std::min(to, static_cast<double>(size_[axis] - 1)));
    }
    near_.clear();
    for (std::int64_t x = first[0]; x <= last[0]; ++x) {
      const auto begin = starts_[static_cast<std::size_t>(x * size_[1] + first[1])];
      const auto end = starts_[static_cast<std::size_t>(x * size_[1] + last[1]) + 1U];
      for (auto i = begin; i < end; ++i) {
        const auto & stored = points_[i];
        const double dx = point[0] - stored[0];
        const double dy = point[1] - stored[1];
        const double squared = dx * dx + dy * dy;
        if (squared < radius_ * radius_) {
          near_.emplace_back(squared, point[2] - stored[2]);
        }
      }
    }
    if (near_.size() > neighbours) {
      std::nth_element(near_.begin(), near_.begin() + neighbours, near_.end());
      near_.resize(neighbours);
    }
    if (near_.empty()) {
      return none;
    }
    const auto best = std::min_element(near_.begin(), near_.end(),
        [](const auto & a, const auto & b) {
          return std::make_pair(std::abs(a.second), a.first) <
                 std::make_pair(std::abs(b.second), b.first);
        });
    return std::abs(best->second) < level_gap ? best->second : none;
  }

private:
  void prune()
  {
    points_.erase(std::remove_if(points_.begin(), points_.end(),
      [this](const GroundPoint & point) {return !lowest_.ground(point);}), points_.end());
    points_.shrink_to_fit();
  }

  std::size_t cellOf(const GroundPoint & point) const
  {
    const auto x = static_cast<std::int64_t>(std::floor((point[0] - low_[0]) / cell_));
    const auto y = static_cast<std::int64_t>(std::floor((point[1] - low_[1]) / cell_));
    return static_cast<std::size_t>(x * size_[1] + y);
  }

  LowestPoints lowest_;
  std::deque<GroundPoint> points_;  // grows and shrinks without a second copy
  std::size_t limit_{500000};
  bool indexed_{false};
  double radius_{0.0}, cell_{1.0};
  std::array<double, 2> low_{};
  std::array<std::int64_t, 2> size_{};
  std::vector<std::uint32_t> starts_;
  std::vector<std::pair<double, double>> near_;
};
}  // namespace lidarslam_core
#endif  // LIDARSLAM_CORE__PYTHON_GROUND_HPP_
