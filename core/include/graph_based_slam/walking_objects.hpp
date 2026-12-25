// Copyright 2026 lidarslam_ros2 contributors.
// SPDX-License-Identifier: BSD-2-Clause
#ifndef GRAPH_BASED_SLAM__WALKING_OBJECTS_HPP_
#define GRAPH_BASED_SLAM__WALKING_OBJECTS_HPP_

// Finds the points of compact things that walk (people), scan by scan, so that the odometry does
// not have to align to them. In a long corridor little else tells how far the robot has come:
// people who keep its pace then look like a world that stands still, and the odometry slips.
//
// Each scan is cut into connected clusters of ground cells within a height band. Clusters no
// wider than a person or two are followed from scan to scan in the odometry frame. One that has
// moved steadily for a second counts as walking for as long as it is followed, also when it stops.

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <utility>
#include <vector>

namespace graphslam
{
namespace walking_objects
{

struct Config
{
  // Height band [m] relative to the sensor, up along gravity: above the floor, below the ceiling.
  double min_z {-0.45};
  double max_z {1.3};
  double min_range {0.3};  // [m]
  double max_range {20.0};  // [m]
  double cell {0.25};  // [m] points in neighbouring cells belong together
  double max_size {1.3};  // [m] a cluster wider than this along x or y is not followed
  double min_height {0.25};  // [m] nor one lower than this
  std::size_t min_points {4};
  double min_speed {0.3};  // [m/s]
  double max_speed {2.5};  // [m/s]
  double min_travel {0.45};  // [m] within history_sec
  double max_deviation {0.35};  // [m] from a steady motion, over the history
  double min_history_sec {1.0};
  double history_sec {1.6};
  std::size_t min_sightings {6};
  double gate {0.6};  // [m] from where a cluster is expected, plus gate_growth per unseen second
  double gate_growth {0.5};  // [m/s]
  double forget_sec {1.5};  // one not seen for this long is followed no more
};

class WalkingObjects
{
public:
  explicit WalkingObjects(const Config & config = Config())
  : config_(config) {}

  // Takes the scan of time stamp [s]: points in the sensor frame and the sensor's (predicted)
  // pose in the odometry frame. Returns the indices of the points on walking things, ascending.
  std::vector<std::size_t> observe(
    double stamp, const Eigen::Isometry3d & sensor, const std::vector<Eigen::Vector3f> & points)
  {
    std::vector<Cluster> clusters = cluster(sensor, points);
    // Those followed longest choose first.
    std::stable_sort(
      tracks_.begin(), tracks_.end(), [](const Track & a, const Track & b) {
        return a.seen.size() > b.seen.size();
      });
    std::vector<bool> taken(clusters.size(), false);
    std::vector<std::size_t> walking;
    std::vector<Track> kept;
    kept.reserve(tracks_.size() + clusters.size());
    for (Track & track : tracks_) {
      const double unseen = stamp - track.seen.back().first;
      if (!(unseen >= 0.0) || unseen >= config_.forget_sec) {  // or the clock went back
        continue;
      }
      const Eigen::Vector2d expected = track.seen.back().second + unseen * track.velocity;
      double nearest = config_.gate + config_.gate_growth * unseen;
      std::size_t match = clusters.size();
      for (std::size_t i = 0; i < clusters.size(); ++i) {
        const double distance = (clusters[i].centre - expected).norm();
        if (!taken[i] && distance < nearest) {
          nearest = distance;
          match = i;
        }
      }
      if (match < clusters.size()) {
        taken[match] = true;
        track.seen.emplace_back(stamp, clusters[match].centre);
        while (track.seen.front().first <= stamp - config_.history_sec) {
          track.seen.pop_front();
        }
        judge(track);
        if (track.walks) {
          walking.insert(
            walking.end(), clusters[match].points.begin(), clusters[match].points.end());
        }
      }
      kept.push_back(std::move(track));
    }
    for (std::size_t i = 0; i < clusters.size(); ++i) {
      if (!taken[i]) {
        Track track;
        track.seen.emplace_back(stamp, clusters[i].centre);
        kept.push_back(std::move(track));
      }
    }
    tracks_ = std::move(kept);
    std::sort(walking.begin(), walking.end());
    return walking;
  }

private:
  struct Cluster
  {
    Eigen::Vector2d centre {Eigen::Vector2d::Zero()};
    std::vector<std::size_t> points;
  };

  struct Track
  {
    std::deque<std::pair<double, Eigen::Vector2d>> seen;  // time, centre in the odometry frame
    Eigen::Vector2d velocity {Eigen::Vector2d::Zero()};
    bool walks {false};
  };

  std::vector<Cluster> cluster(
    const Eigen::Isometry3d & sensor, const std::vector<Eigen::Vector3f> & points) const
  {
    // The scan's points by cell, on a grid around the sensor with an empty border.
    constexpr int kNone = -1;
    struct Cell
    {
      int place;  // on the grid
      int first;  // of its points; next_point goes on from there
    };
    const Eigen::Matrix3d rotation = sensor.linear();
    const Eigen::Vector2d origin = sensor.translation().head<2>();
    const double per_metre = 1.0 / config_.cell;
    const int side = 2 * static_cast<int>(std::ceil(config_.max_range * per_metre)) + 4;
    const Eigen::Vector2d corner =
      ((origin * per_metre).array().floor() - 0.5 * side).matrix();  // cells stay put in the world
    std::vector<int> grid(static_cast<std::size_t>(side) * side, kNone);
    std::vector<Cell> cells;
    std::vector<Eigen::Vector3d> level;  // from the sensor, axes of the odometry frame
    std::vector<std::size_t> number;  // of the point in the scan
    std::vector<int> next_point;
    const double nearest = config_.min_range * config_.min_range;
    const double farthest = config_.max_range * config_.max_range;
    for (std::size_t i = 0; i < points.size(); ++i) {
      const Eigen::Vector3d p = rotation * points[i].cast<double>();
      const double range = p.head<2>().squaredNorm();
      if (!(p.z() > config_.min_z && p.z() < config_.max_z && range > nearest &&
        range < farthest))  // nor NaN
      {
        continue;
      }
      const Eigen::Vector2d at = (p.head<2>() + origin) * per_metre - corner;
      const int place = static_cast<int>(at.y()) * side + static_cast<int>(at.x());
      if (grid[place] == kNone) {
        grid[place] = static_cast<int>(cells.size());
        cells.push_back({place, kNone});
      }
      Cell & cell = cells[grid[place]];
      next_point.push_back(cell.first);
      cell.first = static_cast<int>(level.size());
      level.push_back(p);
      number.push_back(i);
    }
    std::vector<Cluster> clusters;
    std::vector<int> open;
    for (const Cell & start : cells) {
      if (grid[start.place] == kNone) {  // part of an earlier cluster
        continue;
      }
      open.assign(1, grid[start.place]);
      grid[start.place] = kNone;
      Cluster found;
      constexpr double kInf = std::numeric_limits<double>::infinity();
      Eigen::Vector3d low = Eigen::Vector3d::Constant(kInf);
      Eigen::Vector3d high = Eigen::Vector3d::Constant(-kInf);
      while (!open.empty()) {
        const Cell cell = cells[open.back()];
        open.pop_back();
        for (int i = cell.first; i != kNone; i = next_point[i]) {
          low = low.cwiseMin(level[i]);
          high = high.cwiseMax(level[i]);
          found.points.push_back(number[i]);
        }
        for (int dy = -side; dy <= side; dy += side) {
          for (int dx = -1; dx <= 1; ++dx) {
            int & next = grid[cell.place + dy + dx];
            if (next != kNone) {
              open.push_back(next);
              next = kNone;
            }
          }
        }
      }
      const Eigen::Vector3d size = high - low;
      if (found.points.size() < config_.min_points || size.z() < config_.min_height ||
        std::max(size.x(), size.y()) > config_.max_size)
      {
        continue;
      }
      found.centre = origin + 0.5 * (low + high).head<2>();
      clusters.push_back(std::move(found));
    }
    return clusters;
  }

  // Updates the velocity of a track, and whether it walks, once its history is long enough.
  void judge(Track & track) const
  {
    const auto & seen = track.seen;
    if (seen.size() < config_.min_sightings ||
      seen.back().first - seen.front().first < config_.min_history_sec - 1e-3)
    {
      return;
    }
    const std::size_t quarter = std::max<std::size_t>(1, seen.size() / 4);
    double t0 = 0.0;
    double t1 = 0.0;
    Eigen::Vector2d p0 = Eigen::Vector2d::Zero();
    Eigen::Vector2d p1 = Eigen::Vector2d::Zero();
    for (std::size_t i = 0; i < quarter; ++i) {
      t0 += seen[i].first / quarter;
      p0 += seen[i].second / quarter;
      t1 += seen[seen.size() - 1 - i].first / quarter;
      p1 += seen[seen.size() - 1 - i].second / quarter;
    }
    track.velocity = (p1 - p0) / (t1 - t0);
    double deviation = 0.0;
    for (const auto & [time, centre] : seen) {
      deviation = std::max(
        deviation, (centre - (p0 + (time - t0) * track.velocity)).norm());
    }
    const double speed = track.velocity.norm();
    const bool pace = config_.min_speed < speed && speed < config_.max_speed;
    const bool far = (p1 - p0).norm() > config_.min_travel;
    track.walks = track.walks || (pace && far && deviation < config_.max_deviation);
  }

  Config config_;
  std::vector<Track> tracks_;
};

}  // namespace walking_objects
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__WALKING_OBJECTS_HPP_
