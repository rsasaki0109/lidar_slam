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
//    copyright notice, this list of conditions and the following disclaimer
//    in the documentation and/or other materials provided with the
//    distribution.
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

// Whether the submaps already kept show everything a new submap shows (drop_covered_submaps,
// docs/roadmap/edge-lifelong-2026-12.md). A robot that drives the same places all day then keeps
// one lap of them, and what it sees there for the first time.

#ifndef GRAPH_BASED_SLAM__SUBMAP_COVERAGE_HPP_
#define GRAPH_BASED_SLAM__SUBMAP_COVERAGE_HPP_

#include <Eigen/Core>  // NOLINT(build/include_order)

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_set>
#include <vector>

namespace graphslam
{
namespace submap_coverage
{

struct Config
{
  // Cells of this size [m]; a cell counts as covered when it or a neighbour holds a point of the
  // kept submaps, so a surface may lie up to about this far from where it was.
  double cell_size {0.3};
  // Points of the new submap farther from its origin are not looked at [m]: far surfaces are hit
  // by single points, which never repeat.
  double max_range {15.0};
  // Kept submaps farther from the new one do not count [m], and at most this many nearest do.
  double max_distance {6.0};
  int max_references {8};
  // Covered when at least this share of the cells is, and no connected group of uncovered cells
  // has this many (an object that was not there before).
  double min_ratio {0.97};
  int min_new_cells {8};
};

struct Coverage
{
  std::size_t cells {0U};
  std::size_t uncovered {0U};
  std::size_t largest_uncovered {0U};  // cells of the largest connected uncovered group
  bool covered {false};
};

inline std::int64_t cellKey(std::int64_t x, std::int64_t y, std::int64_t z)
{
  constexpr std::int64_t kHalf = std::int64_t{1} << 20;
  return ((x + kHalf) << 42) | ((y + kHalf) << 21) | (z + kHalf);
}

inline std::int64_t neighbourKey(std::int64_t key, int dx, int dy, int dz)
{
  return key + dx * (std::int64_t{1} << 42) + dy * (std::int64_t{1} << 21) + dz;
}

// The cells of points, all in one frame.
class CellSet
{
public:
  explicit CellSet(double cell_size)
  : scale_(1.0 / cell_size) {}

  void add(const Eigen::Vector3d & point)
  {
    if (!point.allFinite()) {
      return;
    }
    cells_.insert(
      cellKey(
        static_cast<std::int64_t>(std::floor(point.x() * scale_)),
        static_cast<std::int64_t>(std::floor(point.y() * scale_)),
        static_cast<std::int64_t>(std::floor(point.z() * scale_))));
  }
  // The other set must have the same cell size.
  void add(const CellSet & other) {cells_.insert(other.cells_.begin(), other.cells_.end());}
  const std::unordered_set<std::int64_t> & cells() const {return cells_;}

private:
  double scale_;
  std::unordered_set<std::int64_t> cells_;
};

template<typename Visitor>
void forEachNeighbour(std::int64_t key, const Visitor & visit)
{
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        visit(neighbourKey(key, dx, dy, dz));
      }
    }
  }
}

inline Coverage evaluate(const CellSet & submap, const CellSet & kept, const Config & config)
{
  Coverage out;
  out.cells = submap.cells().size();
  std::unordered_set<std::int64_t> uncovered;
  for (const std::int64_t key : submap.cells()) {
    bool found = false;
    forEachNeighbour(key, [&](std::int64_t near) {found = found || kept.cells().count(near) > 0U;});
    if (!found) {
      uncovered.insert(key);
    }
  }
  out.uncovered = uncovered.size();
  std::vector<std::int64_t> open;
  while (!uncovered.empty()) {
    std::size_t size = 0U;
    open.push_back(*uncovered.begin());
    uncovered.erase(uncovered.begin());
    while (!open.empty()) {
      const std::int64_t key = open.back();
      open.pop_back();
      ++size;
      forEachNeighbour(
        key, [&](std::int64_t near) {
          if (uncovered.erase(near) > 0U) {
            open.push_back(near);
          }
        });
    }
    out.largest_uncovered = std::max(out.largest_uncovered, size);
  }
  out.covered = out.cells > 0U && !kept.cells().empty() &&
    static_cast<double>(out.cells - out.uncovered) >=
    config.min_ratio * static_cast<double>(out.cells) &&
    out.largest_uncovered < static_cast<std::size_t>(std::max(1, config.min_new_cells));
  return out;
}

}  // namespace submap_coverage
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__SUBMAP_COVERAGE_HPP_
