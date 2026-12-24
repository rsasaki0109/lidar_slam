// Copyright 2026 lidarslam_ros2 contributors.
// SPDX-License-Identifier: BSD-2-Clause
#ifndef LIDARSLAM_CORE__PYTHON_MAP_CHANGES_HPP_
#define LIDARSLAM_CORE__PYTHON_MAP_CHANGES_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <fstream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#if defined(__GLIBC__)
#include <malloc.h>
#endif

#include "graph_based_slam/map_change_evidence.hpp"
#include "graph_based_slam/map_store.hpp"

namespace lidarslam_core
{
namespace changes = graphslam::map_change;

using ChangeScan = Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>;

inline std::vector<changes::Point> scanEndpoints(
  const changes::Point & origin, const Eigen::Ref<const ChangeScan> & endpoints)
{
  if (!changes::usable(origin)) {
    throw std::invalid_argument("invalid change-evidence sensor origin");
  }
  std::unordered_set<changes::Voxel, changes::VoxelHash> occupied;
  std::vector<changes::Point> rays;
  for (Eigen::Index i = 0; i < endpoints.rows(); ++i) {
    const changes::Point point{endpoints(i, 0), endpoints(i, 1), endpoints(i, 2)};
    if (changes::usable(point) && changes::squaredDistance(origin, point) <= 1600.0 &&
      occupied.insert(changes::voxel(point)).second)
    {
      rays.push_back(point);
    }
  }
  return rays;
}

struct VoxelCentroid
{
  Eigen::Vector3d sum{Eigen::Vector3d::Zero()};
  std::size_t count{0};
};

inline std::unordered_map<changes::Voxel, VoxelCentroid, changes::VoxelHash> submapCentroids(
  const graphslam::map_store::StoredSubmap & stored)
{
  std::unordered_map<changes::Voxel, VoxelCentroid, changes::VoxelHash> centers;
  const auto cloud = graphslam::map_store::submapCloud(stored);
  for (const auto & point : *cloud) {
    const changes::Point local{point.x, point.y, point.z};
    if (changes::usable(local)) {
      auto & center = centers[changes::voxel(local)];
      center.sum += point.getVector3fMap().cast<double>();
      ++center.count;
    }
  }
  return centers;
}

// Return the heap's free pages to the system (glibc keeps them otherwise; elsewhere nothing to
// do). Building the change evidence frees many small temporary blocks between the ones it keeps.
inline void releaseFreeMemory()
{
#if defined(__GLIBC__)
  malloc_trim(0);
#endif
}

class MapChangeEvidence
{
public:
  using Poses = std::vector<std::vector<Eigen::Matrix4d>>;
  using Scan = ChangeScan;
  // session, submap, local voxel xyz, hits, misses, separated views, decision
  using EvidenceRow = std::array<std::int64_t, 9>;
  // The same for the rows that change the map, which are held in memory next to the stored voxels.
  using ChangedRow = std::array<std::int32_t, 9>;

  // The stored voxels that rays passed and the session does not show: those still in the map, and
  // the heights that all of them reach in each cell of 0.3 m. After some sessions most have left
  // the map already.
  struct LeavingVoxels
  {
    struct Voxel
    {
      std::int32_t session, submap;
      changes::Voxel local;
      std::int32_t hits, misses;
      changes::Point center;
    };
    struct Cell
    {
      changes::Voxel key;
      double low, high;
    };

    static changes::Voxel cellOf(const changes::Point & center)
    {
      constexpr double cell_m = 0.3;
      changes::Voxel cell;
      for (std::size_t axis = 0; axis < 3; ++axis) {
        cell[axis] = static_cast<int>(std::floor(center[axis] / cell_m));
      }
      return cell;
    }

    void add(const changes::Point & center)
    {
      cells.push_back({cellOf(center), center[2], center[2]});
      if (cells.size() >= limit) {
        merge();
        limit = std::max(limit, 2U * cells.size());
      }
    }

    // One entry per cell, sorted.
    void merge()
    {
      std::sort(cells.begin(), cells.end(),
        [](const Cell & a, const Cell & b) {return a.key < b.key;});
      std::size_t used = 0;
      for (std::size_t i = 0; i < cells.size(); ++i) {
        if (used > 0 && cells[used - 1U].key == cells[i].key) {
          cells[used - 1U].low = std::min(cells[used - 1U].low, cells[i].low);
          cells[used - 1U].high = std::max(cells[used - 1U].high, cells[i].high);
        } else {
          cells[used++] = cells[i];
        }
      }
      cells.resize(used);
    }

    std::deque<Voxel> voxels;
    std::deque<Cell> cells;
    std::size_t limit{500000};
  };

  MapChangeEvidence(const std::vector<std::string> & directories, const Poses & poses)
  {
    if (directories.size() != poses.size()) {
      throw std::invalid_argument("expected one absolute pose list per reference session");
    }
    for (std::size_t session = 0; session < directories.size(); ++session) {
      graphslam::map_store::SessionMap stored;
      std::string error;
      if (!graphslam::map_store::readSession(directories[session], stored, error)) {
        throw std::runtime_error(error);
      }
      if (poses[session].size() != stored.submaps.size()) {
        throw std::invalid_argument("change evidence poses do not match the stored submaps");
      }
      for (std::size_t submap = 0; submap < stored.submaps.size(); ++submap) {
        addSubmap(session, submap, stored.submaps[submap], poses[session][submap]);
      }
    }
    index();
    releaseFreeMemory();
  }

  void observe(const changes::Point & origin, const Eigen::Ref<const Scan> & endpoints)
  {
    observeRays(origin, scanEndpoints(origin, endpoints));
  }

  std::vector<EvidenceRow> snapshot() const
  {
    std::vector<EvidenceRow> rows(marked());
    sortedRows(rows.data());
    return rows;
  }

  // Number of rows: the stored voxels a scan has hit or seen through.
  std::size_t marked() const
  {
    return static_cast<std::size_t>(std::count_if(states_.begin(), states_.end(),
      [](const State & state) {return state.marked;}));
  }

  // Writes the marked() rows to out, sorted (as Python sorts lists of their values).
  void sortedRows(EvidenceRow * out) const
  {
    std::size_t n = 0;
    for (const auto & state : states_) {
      if (!state.marked) {
        continue;
      }
      const bool remove = state.separated &&
        state.misses >= 8 * std::max(std::int32_t{1}, state.hits);
      const bool keep = state.hits >= 2 && state.hits >= state.misses;
      out[n++] = {state.session, state.submap, state.local[0], state.local[1],
        state.local[2], state.hits, state.misses, state.separated, remove ? 2 : (keep ? 1 : 0)};
    }
    std::sort(out, out + n);
  }

  // The decisions that change the map, for a session that keeps a place once: against the masks of
  // the reference sessions and the surfaces of the written session in directory at its absolute
  // submap poses. A voxel leaves the map when rays passed it at least four times, four times as
  // often as they hit it and from separated places, and the session shows no surface within
  // same_surface_m (a surface seen again a few centimetres off has not gone). What lies flat at the
  // bottom stays (standing()): rays pass just above a sparsely seen floor. A removed voxel
  // comes back when the session shows a surface there again.
  std::vector<EvidenceRow> changedRows(
    const std::string & directory, const std::vector<Eigen::Matrix4d> & poses,
    const graphslam::map_store::RemovedVoxels & removed)
  {
    forEachSubmap(directory, poses, [this](const auto & points) {show(points);});
    std::deque<ChangedRow> rows;
    LeavingVoxels leaving;
    judge({removed, {}}, rows, leaving);
    addStanding(leaving, rows);
    std::vector<EvidenceRow> out;
    out.reserve(rows.size());
    for (const auto & row : rows) {
      out.emplace_back();
      std::copy(row.begin(), row.end(), out.back().begin());
    }
    return out;
  }

private:
  friend class RefinedNewPointEvidence;
  friend class SpilledMapChangeEvidence;

  // The removal masks, and which of them are those of the reference sessions (all in order when
  // empty).
  struct Removed
  {
    const graphslam::map_store::RemovedVoxels & masks;
    std::vector<std::size_t> sessions;
  };

  // The points of each submap of a written session at its absolute submap poses.
  template<typename Visit>
  static void forEachSubmap(
    const std::string & directory, const std::vector<Eigen::Matrix4d> & poses, Visit visit)
  {
    graphslam::map_store::SessionMap session;
    std::string error;
    if (!graphslam::map_store::readSession(directory, session, error)) {
      throw std::runtime_error(error);
    }
    if (poses.size() != session.submaps.size()) {
      throw std::invalid_argument("expected one pose per submap of the session");
    }
    std::vector<changes::Point> points;
    for (std::size_t i = 0; i < poses.size(); ++i) {
      points.clear();
      // Held while its points are read.
      const auto cloud = graphslam::map_store::submapCloud(session.submaps[i]);
      for (const auto & stored : *cloud) {
        const Eigen::Vector3d world = poses[i].topLeftCorner<3, 3>() *
          stored.getVector3fMap().cast<double>() + poses[i].topRightCorner<3, 1>();
        const changes::Point point{world.x(), world.y(), world.z()};
        if (changes::usable(point)) {
          points.push_back(point);
        }
      }
      visit(points);
    }
  }

  // Marks the voxels the session shows a surface at.
  void show(const std::vector<changes::Point> & points)
  {
    constexpr double same_surface_m = 0.15;
    for (const auto & point : points) {
      visitAround(point, same_surface_m, [&](State & state) {
          if (!state.shown && changes::squaredDistance(point, state.center) <=
          same_surface_m * same_surface_m)
          {
            state.shown = true;
          }
        });
    }
  }

  // Adds the rows of the voxels that come back, and those that leave unless they lie flat.
  void judge(
    const Removed & removed, std::deque<ChangedRow> & rows, LeavingVoxels & leaving) const
  {
    for (const auto & state : states_) {
      const bool gone = state.separated &&
        state.misses >= 4 * std::max(std::int32_t{1}, state.hits);
      const bool seen = (state.hits >= 2 && state.hits >= state.misses) || (state.shown && !gone);
      if (gone && !state.shown) {
        leaving.add(state.center);
        if (!isRemoved(removed, state)) {
          leaving.voxels.push_back({state.session, state.submap, state.local, state.hits,
              state.misses, state.center});
        }
      } else if (seen && isRemoved(removed, state)) {
        rows.push_back(changedRow(state, state.separated, 1));
      }
    }
  }

  // Adds the voxels that rays passed at least four times, four times as often as they hit them and
  // from separated places, whatever else the session shows there. Of the others, seldom gets those
  // hit at most twice.
  void judgeOwn(LeavingVoxels & leaving, std::vector<LeavingVoxels::Voxel> & seldom) const
  {
    for (const auto & state : states_) {
      const bool gone = state.separated &&
        state.misses >= 4 * std::max(std::int32_t{1}, state.hits);
      if (!gone && state.hits > 2) {
        continue;
      }
      const LeavingVoxels::Voxel voxel{state.session, state.submap, state.local, state.hits,
        state.misses, state.center};
      if (gone) {
        leaving.add(state.center);
        leaving.voxels.push_back(voxel);
      } else {
        seldom.push_back(voxel);
      }
    }
  }

  // Adds the rows of the voxels that leave the map to those that come back, and sorts all.
  static void addStanding(LeavingVoxels & leaving, std::deque<ChangedRow> & rows)
  {
    standing(leaving, [&](const LeavingVoxels::Voxel & voxel) {
        rows.push_back(changedRow(voxel, true, 2));
      });
    std::sort(rows.begin(), rows.end());
  }

  void observeRays(const changes::Point & origin, const std::vector<changes::Point> & rays)
  {
    ++frame_;
    origins_.push_back(origin);
    const double hit_radius = refined_ ? .10 : .09;
    // Finish counting hits first so the same frame cannot also count a miss.
    for (const auto & point : rays) {
      visitAround(point, hit_radius, [&](State & state) {
          if (state.last_hit != frame_ &&
          changes::squaredDistance(point, state.center) <= hit_radius * hit_radius)
          {
            state.last_hit = frame_;
            ++state.hits;
            state.marked = true;
          }
        });
    }
    for (const auto & point : rays) {
      const Eigen::Vector3d ray(point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]);
      const double length = refined_ ? ray.norm() : 0.;
      const auto miss = [&](State & state) {
          if (state.last_hit == frame_ || state.last_miss == frame_) {
            return;
          }
          if (refined_) {
            const Eigen::Vector3d delta(state.center[0] - origin[0],
              state.center[1] - origin[1], state.center[2] - origin[2]);
            const double depth = ray.dot(delta) / length;
            if (depth <= 0. || depth > length - changes::ray_margin_m ||
              delta.squaredNorm() - depth * depth > .085 * .085)
            {
              return;
            }
          }
          state.last_miss = frame_;
          if (state.misses++ == 0) {
            state.first_view = static_cast<std::int32_t>(origins_.size() - 1U);
          } else if (!state.separated) {
            state.separated =
              changes::squaredDistance(origin, origins_[state.first_view]) >= .5 * .5;
          }
          state.marked = true;
        };
      changes::traceFree(origin, point, [&](const auto & cell) {
        for (std::size_t axis = 0; axis < 2; ++axis) {
          // Past the last column on its way out: nothing to see any more.
          if ((cell[axis] > high_[axis] && ray[axis] >= 0.) ||
            (cell[axis] < low_[axis] && ray[axis] <= 0.))
          {
            return false;
          }
        }
        if (grid_.used() && !refined_) {
          // Every ray through a cell says the same: one a frame is enough.
          const auto bit = grid_.bit(cell);
          if (bit != CellGrid::kNone && grid_.take(bit)) {
            visitRange(grid_.range(bit), miss);
          }
        } else {
          visitCell(cell, miss);
        }
        return true;
      });
    }
    grid_.reopen();
  }
  // One stored voxel centroid: 72 bytes. The frame counters fit 32 bits (a frame is one
  // submap of the session being recorded).
  struct State
  {
    std::int32_t session, submap;
    changes::Voxel local;
    changes::Point center;
    std::int32_t first_view{-1};  // in origins_
    std::int32_t hits{0}, misses{0}, last_hit{-1}, last_miss{-1};
    bool separated{false}, marked{false}, shown{false};
  };

  template<typename Stored>
  static ChangedRow changedRow(const Stored & state, bool separated, std::int32_t decision)
  {
    return {state.session, state.submap, state.local[0], state.local[1], state.local[2],
      state.hits, state.misses, separated, decision};
  }

  // Of each connected group (0.3 m cells touching each other), the voxels in columns of cells that
  // are at least 0.3 m high, and those at least 0.3 m above the group's lowest: not the floor
  // around something that stood on it. visit(voxel) gets those of leaving.voxels.
  template<typename Visit>
  static void standing(LeavingVoxels & leaving, Visit visit)
  {
    constexpr double min_height_m = 0.3;
    leaving.merge();
    const auto & cells = leaving.cells;
    const auto find = [&cells](const changes::Voxel & key) {
        return std::lower_bound(cells.begin(), cells.end(), key,
                 [](const auto & cell, const auto & wanted) {return cell.key < wanted;});
      };
    // From where on the voxels of each cell stand: anywhere in a high column.
    std::vector<double> from(cells.size());
    std::vector<bool> taken(cells.size(), false);
    std::vector<std::size_t> group;
    for (std::size_t first = 0; first < cells.size(); ++first) {
      if (taken[first]) {
        continue;
      }
      group.assign(1, first);
      taken[first] = true;
      for (std::size_t open = 0; open < group.size(); ++open) {
        const auto cell = cells[group[open]].key;
        for (int x = -1; x <= 1; ++x) {
          for (int y = -1; y <= 1; ++y) {
            // The three cells above each other are neighbours in the sorted order.
            const changes::Voxel highest{cell[0] + x, cell[1] + y, cell[2] + 1};
            for (auto found = find({cell[0] + x, cell[1] + y, cell[2] - 1});
              found != cells.end() && found->key <= highest; ++found)
            {
              const auto index = static_cast<std::size_t>(found - cells.begin());
              if (!taken[index]) {
                taken[index] = true;
                group.push_back(index);
              }
            }
          }
        }
      }
      double lowest = std::numeric_limits<double>::infinity();
      std::map<std::pair<int, int>, std::pair<double, double>> columns;
      for (const std::size_t index : group) {
        const auto & cell = cells[index];
        lowest = std::min(lowest, cell.low);
        const auto range = columns.emplace(std::make_pair(cell.key[0], cell.key[1]),
            std::make_pair(cell.low, cell.high)).first;
        range->second.first = std::min(range->second.first, cell.low);
        range->second.second = std::max(range->second.second, cell.high);
      }
      for (const std::size_t index : group) {
        const auto & range = columns.at({cells[index].key[0], cells[index].key[1]});
        from[index] = range.second - range.first >= min_height_m ?
          -std::numeric_limits<double>::infinity() : lowest + min_height_m;
      }
    }
    for (const auto & voxel : leaving.voxels) {
      const auto cell = find(LeavingVoxels::cellOf(voxel.center));
      if (voxel.center[2] >= from[static_cast<std::size_t>(cell - cells.begin())]) {
        visit(voxel);
      }
    }
  }

  template<typename Stored>
  static bool isRemoved(const Removed & removed, const Stored & state)
  {
    const auto session = removed.sessions.empty() ? static_cast<std::size_t>(state.session) :
      removed.sessions.at(state.session);
    if (session >= removed.masks.size()) {
      return false;
    }
    const auto & submaps = removed.masks[session];
    const auto found = submaps.find(static_cast<std::size_t>(state.submap));
    return found != submaps.end() && found->second.count(state.local) > 0;
  }

  void addSubmap(
    std::size_t session, std::size_t submap,
    const graphslam::map_store::StoredSubmap & stored, const Eigen::Matrix4d & pose,
    const Eigen::Vector3d * range_origin = nullptr)
  {
    for (const auto & entry : submapCentroids(stored)) {
      const Eigen::Vector3d local = entry.second.sum / entry.second.count;
      if (range_origin && (local - *range_origin).squaredNorm() > 1600.) {
        continue;
      }
      const Eigen::Vector3d center = pose.topLeftCorner<3, 3>() * local + pose.topRightCorner<3, 1>();
      const changes::Point world{center.x(), center.y(), center.z()};
      if (changes::usable(world)) {
        states_.push_back({static_cast<std::int32_t>(session), static_cast<std::int32_t>(submap),
          entry.first, world});
      }
    }
  }

  // Where a state goes: the block of 8 x 8 x 8 cells it is in (21 bits an axis: a usable point is
  // within 1e6 m), its cell in the block (9 bits) and its present place.
  struct Order
  {
    std::uint64_t block, cell_state;

    static Order of(const changes::Voxel & cell, std::uint32_t state)
    {
      std::uint64_t block = 0, inside = 0;
      for (std::size_t axis = 0; axis < 3; ++axis) {
        block = block << 21 | static_cast<std::uint64_t>((cell[axis] >> 3) + kMiddle);
        inside = inside << 3 | static_cast<std::uint64_t>(cell[axis] & 7);
      }
      return {block, inside << 32 | state};
    }

    changes::Voxel cell() const
    {
      changes::Voxel out;
      for (std::size_t axis = 0; axis < 3; ++axis) {
        const auto up = static_cast<unsigned>(2U - axis);
        const int high = static_cast<int>(block >> (21U * up) & 0x1fffffU) - kMiddle;
        out[axis] = high * 8 + static_cast<int>(cell_state >> (32U + 3U * up) & 7U);
      }
      return out;
    }

    std::size_t state() const {return static_cast<std::uint32_t>(cell_state);}
    void setState(std::size_t state) {cell_state = cell_state >> 32 << 32 | state;}

    static constexpr int kMiddle = 1 << 20;
  };

  // Group the states by world cell in place, so that a cell is one range of states_ (the rows
  // are sorted when they are written, so their order here does not matter). states_ is a deque:
  // it grows and sorts without a second copy of the states.
  void index()
  {
    if (states_.size() >= static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())) {
      throw std::length_error("too many stored voxels for change evidence");
    }
    std::vector<Order> order;
    order.reserve(states_.size());
    for (std::size_t i = 0; i < states_.size(); ++i) {
      order.push_back(Order::of(changes::voxel(states_[i].center), static_cast<std::uint32_t>(i)));
    }
    std::sort(order.begin(), order.end(), [](const Order & a, const Order & b) {
        return a.block != b.block ? a.block < b.block : a.cell_state < b.cell_state;
      });
    // Move the states to their places, one cycle of the permutation after the other.
    for (std::size_t first = 0; first < order.size(); ++first) {
      if (order[first].state() == first) {
        continue;
      }
      const State held = states_[first];
      std::size_t to = first;
      for (std::size_t from = order[to].state(); from != first; from = order[to].state()) {
        states_[to] = states_[from];
        order[to].setState(to);
        to = from;
      }
      states_[to] = held;
      order[to].setState(to);
    }
    cells_.clear();
    const auto key = [&order](std::size_t i) {return order[i].cell();};
    if (grid_.build(states_.size(), key)) {
      return;
    }
    std::size_t count = 0;
    for (std::size_t i = 0; i < states_.size(); ++i) {
      count += i == 0 || key(i) != key(i - 1);
    }
    cells_.reserve(count);
    for (std::size_t begin = 0; begin < states_.size(); ) {
      const auto cell = key(begin);
      std::size_t end = begin + 1;
      while (end < states_.size() && key(end) == cell) {
        ++end;
      }
      cells_.emplace(cell, std::make_pair(static_cast<std::uint32_t>(begin),
        static_cast<std::uint32_t>(end)));
      begin = end;
    }
  }

  // Visits the states of the cells that reach within radius (at most a cell) of the point.
  template<typename Visit>
  void visitAround(const changes::Point & point, double radius, Visit visit)
  {
    const auto cell = changes::voxel(point);
    for (std::size_t axis = 0; axis < 2; ++axis) {
      if (cell[axis] < low_[axis] - std::int64_t{1} || cell[axis] > high_[axis] + std::int64_t{1}) {
        return;
      }
    }
    // Squared distances to the cells before, at and after the point's, by axis.
    std::array<std::array<double, 3>, 3> away{};
    for (std::size_t axis = 0; axis < 3; ++axis) {
      const double before = point[axis] - cell[axis] * changes::voxel_m;
      const double after = (cell[axis] + 1.0) * changes::voxel_m - point[axis];
      away[axis] = {before * before, 0.0, after * after};
    }
    // A little more than the radius: which cell a point at a border is in is subject to rounding.
    const double most = (radius + 1e-6) * (radius + 1e-6);
    for (int x = 0; x < 3; ++x) {
      for (int y = 0; y < 3; ++y) {
        const double across = away[0][x] + away[1][y];
        for (int z = 0; z < 3; ++z) {
          if (across + away[2][z] <= most) {
            visitCell({cell[0] + x - 1, cell[1] + y - 1, cell[2] + z - 1}, visit);
          }
        }
      }
    }
  }

  template<typename Visit>
  void visitCell(const changes::Voxel & key, Visit visit)
  {
    if (key[0] < low_[0] || key[0] > high_[0] || key[1] < low_[1] || key[1] > high_[1]) {
      return;
    }
    if (grid_.used()) {
      const auto bit = grid_.bit(key);
      if (bit != CellGrid::kNone && grid_.occupied(bit)) {
        visitRange(grid_.range(bit), visit);
      }
      return;
    }
    const auto found = cells_.find(key);
    if (found != cells_.end()) {
      visitRange(found->second, visit);
    }
  }

  using Range = std::pair<std::uint32_t, std::uint32_t>;

  template<typename Visit>
  void visitRange(const Range & range, Visit visit)
  {
    for (auto id = range.first; id < range.second; ++id) {
      visit(states_[id]);
    }
  }

  // Finds the states of a cell when they are sorted by block of 8 x 8 x 8 cells, then by cell: one
  // bit per cell of the blocks with states, and as many states as the occupied cells before it
  // say. A ray mostly crosses empty blocks and cells, which take a look at one number and one bit.
  class CellGrid
  {
public:
    static constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();

    static changes::Voxel block(const changes::Voxel & key)
    {
      return {key[0] >> 3, key[1] >> 3, key[2] >> 3};
    }

    // keyOf(i): the cell of state i. False when the states lie too far apart.
    template<typename KeyOf>
    bool build(std::size_t states, KeyOf keyOf)
    {
      blocks_.clear();
      bits_.clear();
      before_.clear();
      starts_.clear();
      if (states == 0) {
        return false;
      }
      low_ = block(keyOf(0));
      changes::Voxel high = low_;
      for (std::size_t i = 1; i < states; ++i) {
        const auto key = block(keyOf(i));
        for (std::size_t axis = 0; axis < 3; ++axis) {
          low_[axis] = std::min(low_[axis], key[axis]);
          high[axis] = std::max(high[axis], key[axis]);
        }
      }
      double volume = 1.0;
      for (std::size_t axis = 0; axis < 3; ++axis) {
        size_[axis] = static_cast<std::int64_t>(high[axis]) - low_[axis] + 1;
        volume *= static_cast<double>(size_[axis]);
      }
      // At most 16 bytes per state, a fifth of what the state takes.
      if (volume > std::max(65536.0, 4.0 * static_cast<double>(states))) {
        return false;
      }
      blocks_.assign(static_cast<std::size_t>(volume), kEmpty);
      std::uint32_t used = 0;
      for (std::size_t i = 0; i < states; ++i) {
        auto & entry = blocks_[blockAt(keyOf(i))];
        if (entry == kEmpty) {
          entry = used++;
        }
      }
      bits_.assign(std::size_t{used} * kBlockWords, 0U);
      std::size_t last = kNone;
      for (std::size_t i = 0; i < states; ++i) {
        const std::size_t at = bit(keyOf(i));
        if (at != last) {
          bits_[at / 64U] |= std::uint64_t{1} << (at % 64U);
          starts_.push_back(static_cast<std::uint32_t>(i));
          last = at;
        }
      }
      starts_.push_back(static_cast<std::uint32_t>(states));
      starts_.shrink_to_fit();
      before_.reserve(bits_.size());
      std::uint32_t count = 0;
      for (const auto word : bits_) {
        before_.push_back(count);
        count += static_cast<std::uint32_t>(__builtin_popcountll(word));
      }
      open_ = bits_;
      return true;
    }

    bool used() const {return !bits_.empty();}

    // Where the cell's bit is; kNone in a block without states.
    std::size_t bit(const changes::Voxel & key) const
    {
      const std::size_t at = blockAt(key);
      if (at == kNone || blocks_[at] == kEmpty) {
        return kNone;
      }
      return std::size_t{blocks_[at]} * 512U +
             static_cast<std::size_t>((key[0] & 7) << 6 | (key[1] & 7) << 3 | (key[2] & 7));
    }

    bool occupied(std::size_t bit) const {return bits_[bit / 64U] >> (bit % 64U) & 1U;}

    // Whether the cell is occupied and not taken since reopen(); it is then.
    bool take(std::size_t bit)
    {
      const std::uint64_t mask = std::uint64_t{1} << (bit % 64U);
      auto & word = open_[bit / 64U];
      if (!(word & mask)) {
        return false;
      }
      word &= ~mask;
      taken_.push_back(bit / 64U);
      return true;
    }

    void reopen()
    {
      for (const auto word : taken_) {
        open_[word] = bits_[word];
      }
      taken_.clear();
    }

    Range range(std::size_t bit) const
    {
      const std::uint64_t below = bits_[bit / 64U] & ((std::uint64_t{1} << (bit % 64U)) - 1U);
      const std::size_t cell = before_[bit / 64U] +
        static_cast<std::size_t>(__builtin_popcountll(below));
      return {starts_[cell], starts_[cell + 1U]};
    }

private:
    static constexpr std::size_t kBlockWords = 8;
    static constexpr std::uint32_t kEmpty = std::numeric_limits<std::uint32_t>::max();

    std::size_t blockAt(const changes::Voxel & key) const
    {
      std::size_t at = 0;
      for (std::size_t axis = 0; axis < 3; ++axis) {
        const std::int64_t offset = static_cast<std::int64_t>(key[axis] >> 3) - low_[axis];
        if (offset < 0 || offset >= size_[axis]) {
          return kNone;
        }
        at = at * static_cast<std::size_t>(size_[axis]) + static_cast<std::size_t>(offset);
      }
      return at;
    }

    changes::Voxel low_{};
    std::array<std::int64_t, 3> size_{};
    std::vector<std::uint32_t> blocks_;
    std::vector<std::uint64_t> bits_, open_;
    std::vector<std::uint32_t> before_, starts_;
    std::vector<std::size_t> taken_;
  };

  CellGrid grid_;
  // In place of grid_ when the states lie too far apart for it.
  std::unordered_map<changes::Voxel, Range, changes::VoxelHash> cells_;
  std::deque<State> states_;
  std::vector<changes::Point> origins_;  // of the frames
  std::int64_t frame_{0};
  bool refined_{false};
  // World cells outside these columns hold no state.
  std::array<int, 2> low_{std::numeric_limits<int>::min(), std::numeric_limits<int>::min()};
  std::array<int, 2> high_{std::numeric_limits<int>::max(), std::numeric_limits<int>::max()};
};

// MapChangeEvidence for a store of any size: the stored voxels and the rays of the scans wait in a
// file, and changedRows traces one tile of the site after the other. Only the voxels of one tile
// and those that leave the map are in memory. The rows are those of MapChangeEvidence.
class SpilledMapChangeEvidence
{
public:
  using Poses = MapChangeEvidence::Poses;
  using ChangedRow = MapChangeEvidence::ChangedRow;

  // max_voxels: a tile holds at most this many, unless a single column of the site has more.
  SpilledMapChangeEvidence(
    const std::vector<std::string> & directories, const Poses & poses, const std::string & path,
    std::size_t max_voxels)
  : path_(path), max_voxels_(max_voxels)
  {
    file_.open(path, std::ios::binary | std::ios::in | std::ios::out | std::ios::trunc);
    if (!file_) {
      throw std::runtime_error("cannot write " + path);
    }
    try {
      spillStore(directories, poses);
    } catch (...) {
      remove();
      throw;
    }
  }

  ~SpilledMapChangeEvidence() {remove();}
  SpilledMapChangeEvidence(const SpilledMapChangeEvidence &) = delete;
  SpilledMapChangeEvidence & operator=(const SpilledMapChangeEvidence &) = delete;

  void observe(const changes::Point & origin, const Eigen::Ref<const ChangeScan> & endpoints)
  {
    const auto rays = scanEndpoints(origin, endpoints);
    if (rays.empty()) {
      return;
    }
    // The end points are single precision, so nothing is lost here.
    std::vector<std::array<float, 3>> packed;
    packed.reserve(rays.size());
    for (const auto & point : rays) {
      packed.push_back({static_cast<float>(point[0]), static_cast<float>(point[1]),
          static_cast<float>(point[2])});
    }
    scans_.push_back({origin, write(packed.data(), packed.size()), packed.size()});
  }

  // As MapChangeEvidence::changedRows. sessions: which of the masks are those of the reference
  // sessions (all in order when empty).
  std::deque<ChangedRow> changedRows(
    const std::string & directory, const std::vector<Eigen::Matrix4d> & poses,
    const graphslam::map_store::RemovedVoxels & masks, const std::vector<std::size_t> & sessions)
  {
    const MapChangeEvidence::Removed removed{masks, sessions};
    // The points of the session wait in the file too, with the columns each submap reaches.
    std::vector<Shown> shown;
    MapChangeEvidence::forEachSubmap(directory, poses, [&](const auto & points) {
        if (points.empty()) {
          return;
        }
        Shown submap{write(points.data(), points.size()), points.size(), {}, {}};
        for (std::size_t axis = 0; axis < 2; ++axis) {
          const auto range = std::minmax_element(points.begin(), points.end(),
          [axis](const auto & a, const auto & b) {return a[axis] < b[axis];});
          submap.low[axis] = changes::voxel(*range.first)[axis];
          submap.high[axis] = changes::voxel(*range.second)[axis];
        }
        shown.push_back(submap);
      });
    std::deque<ChangedRow> rows;
    MapChangeEvidence::LeavingVoxels leaving;
    forEachTile([&](MapChangeEvidence & evidence) {
        for (const auto & submap : shown) {
          if (submap.high[0] + 1 >= evidence.low_[0] && submap.low[0] - 1 <= evidence.high_[0] &&
            submap.high[1] + 1 >= evidence.low_[1] && submap.low[1] - 1 <= evidence.high_[1])
          {
            evidence.show(read<changes::Point>(submap.offset, submap.count));
          }
        }
        evidence.judge(removed, rows, leaving);
      });
    MapChangeEvidence::addStanding(leaving, rows);
    return rows;
  }

  // For the written session itself in place of stored ones, with its own scans: the voxels that
  // something moving left. What stood there for only some of the scans was looked through by the
  // others. Parts of it that few scans could look through go with the rest: voxels within reach_m of
  // those that were hit at most twice. What lies flat at the bottom stays, as in changedRows().
  std::deque<ChangedRow> passedRows()
  {
    using Voxel = MapChangeEvidence::LeavingVoxels::Voxel;
    constexpr double reach_m = 0.45;
    MapChangeEvidence::LeavingVoxels leaving;
    std::vector<Chunk> chunks;  // the voxels hit seldom wait in the file
    forEachTile([&](MapChangeEvidence & evidence) {
        std::vector<Voxel> seldom;
        evidence.judgeOwn(leaving, seldom);
        constexpr std::size_t most = 4096;
        for (std::size_t first = 0; first < seldom.size(); first += most) {
          const std::size_t count = std::min(most, seldom.size() - first);
          chunks.push_back({write(seldom.data() + first, count), count});
        }
      });
    std::deque<ChangedRow> rows;
    std::map<Key, std::vector<changes::Point>> passed;  // by square of reach_m
    const auto square = [reach_m](const changes::Point & point) {
        return Key{static_cast<int>(std::floor(point[0] / reach_m)),
        static_cast<int>(std::floor(point[1] / reach_m))};
      };
    MapChangeEvidence::standing(leaving, [&](const Voxel & voxel) {
        rows.push_back(MapChangeEvidence::changedRow(voxel, true, 2));
        passed[square(voxel.center)].push_back(voxel.center);
      });
    for (const auto & chunk : chunks) {
      for (const auto & voxel : read<Voxel>(chunk.offset, chunk.count)) {
        bool near = false;
        double lowest = std::numeric_limits<double>::infinity();
        const auto at = square(voxel.center);
        for (int x = at[0] - 1; x <= at[0] + 1; ++x) {
          for (int y = at[1] - 1; y <= at[1] + 1; ++y) {
            const auto found = passed.find({x, y});
            if (found == passed.end()) {
              continue;
            }
            for (const auto & point : found->second) {
              const double dx = point[0] - voxel.center[0], dy = point[1] - voxel.center[1];
              if (dx * dx + dy * dy <= reach_m * reach_m) {
                lowest = std::min(lowest, point[2]);
                near = near || changes::squaredDistance(point, voxel.center) <= reach_m * reach_m;
              }
            }
          }
        }
        // Not the floor it stood on.
        if (near && voxel.center[2] >= lowest + changes::voxel_m) {
          rows.push_back(MapChangeEvidence::changedRow(voxel, false, 2));
        }
      }
    }
    std::sort(rows.begin(), rows.end());
    return rows;
  }

private:
  static constexpr int kColumnCells = 60;  // 9 m
  static constexpr std::size_t kChunk = 256;

  struct Stored
  {
    std::int32_t session, submap;
    changes::Voxel local;
    std::int32_t unused{0};
    changes::Point center;
  };
  struct Chunk
  {
    std::int64_t offset;
    std::size_t count;
  };
  struct ColumnData
  {
    std::size_t count{0};
    std::vector<Stored> open;
    std::vector<Chunk> chunks;
  };
  struct Scan
  {
    changes::Point origin;
    std::int64_t offset;
    std::size_t count;
  };
  struct Shown
  {
    std::int64_t offset;
    std::size_t count;
    std::array<int, 2> low, high;
  };
  using Key = std::array<int, 2>;
  struct Column
  {
    Key key;
    std::size_t count;
  };

  // Visits the evidence of one tile after the other, with all scans traced.
  template<typename Visit>
  void forEachTile(Visit visit)
  {
    std::vector<Column> columns;
    for (const auto & column : columns_) {
      columns.push_back({column.first, column.second.count});
    }
    for (const auto & tile : tiles(columns)) {
      MapChangeEvidence evidence({}, {});
      load(tile, evidence);
      for (const auto & scan : scans_) {
        trace(scan, evidence);
      }
      visit(evidence);
    }
    releaseFreeMemory();
  }

  void remove()
  {
    file_.close();
    std::remove(path_.c_str());
  }

  template<typename T>
  std::int64_t write(const T * data, std::size_t count)
  {
    const std::int64_t offset = end_;
    file_.seekp(offset);
    file_.write(reinterpret_cast<const char *>(data),
      static_cast<std::streamsize>(count * sizeof(T)));
    if (!file_) {
      throw std::runtime_error("cannot write " + path_);
    }
    end_ += static_cast<std::int64_t>(count * sizeof(T));
    return offset;
  }

  template<typename T>
  std::vector<T> read(std::int64_t offset, std::size_t count)
  {
    std::vector<T> data(count);
    file_.seekg(offset);
    file_.read(reinterpret_cast<char *>(data.data()),
      static_cast<std::streamsize>(count * sizeof(T)));
    if (!file_) {
      throw std::runtime_error("cannot read " + path_);
    }
    return data;
  }

  void spillStore(const std::vector<std::string> & directories, const Poses & poses)
  {
    if (directories.size() != poses.size()) {
      throw std::invalid_argument("expected one absolute pose list per reference session");
    }
    const auto flush = [this](ColumnData & column) {
        if (!column.open.empty()) {
          column.chunks.push_back(
            {write(column.open.data(), column.open.size()), column.open.size()});
          column.open.clear();
        }
      };
    for (std::size_t session = 0; session < directories.size(); ++session) {
      graphslam::map_store::SessionMap stored;
      std::string error;
      if (!graphslam::map_store::readSession(directories[session], stored, error)) {
        throw std::runtime_error(error);
      }
      if (poses[session].size() != stored.submaps.size()) {
        throw std::invalid_argument("change evidence poses do not match the stored submaps");
      }
      for (std::size_t submap = 0; submap < stored.submaps.size(); ++submap) {
        MapChangeEvidence one({}, {});
        one.addSubmap(session, submap, stored.submaps[submap], poses[session][submap]);
        for (const auto & state : one.states_) {
          const auto cell = changes::voxel(state.center);
          auto & column = columns_[{columnOf(cell[0]), columnOf(cell[1])}];
          column.open.push_back({state.session, state.submap, state.local, 0, state.center});
          ++column.count;
          if (column.open.size() >= kChunk) {
            flush(column);
          }
        }
      }
    }
    for (auto & column : columns_) {
      flush(column.second);
      column.second.open.shrink_to_fit();
    }
    releaseFreeMemory();
  }

  static int columnOf(int cell)
  {
    return cell >= 0 ? cell / kColumnCells : -((-cell - 1) / kColumnCells) - 1;
  }

  // Splits the columns into boxes of at most max_voxels_ voxels.
  std::vector<std::vector<Column>> tiles(std::vector<Column> columns) const
  {
    std::vector<std::vector<Column>> done, open;
    if (!columns.empty()) {
      open.push_back(std::move(columns));
    }
    while (!open.empty()) {
      auto part = std::move(open.back());
      open.pop_back();
      std::size_t total = 0;
      Key low = part.front().key, high = low;
      for (const auto & column : part) {
        total += column.count;
        for (std::size_t axis = 0; axis < 2; ++axis) {
          low[axis] = std::min(low[axis], column.key[axis]);
          high[axis] = std::max(high[axis], column.key[axis]);
        }
      }
      if (total <= max_voxels_ || low == high) {
        done.push_back(std::move(part));
        continue;
      }
      const std::size_t axis = high[0] - low[0] >= high[1] - low[1] ? 0 : 1;
      std::sort(part.begin(), part.end(), [axis](const Column & a, const Column & b) {
          return std::make_pair(a.key[axis], a.key[1 - axis]) <
                 std::make_pair(b.key[axis], b.key[1 - axis]);
        });
      // The first line of the second half: at least one line on either side.
      std::size_t before = 0;
      int cut = high[axis];
      for (const auto & column : part) {
        if (column.key[axis] > low[axis] && 2 * before >= total) {
          cut = column.key[axis];
          break;
        }
        before += column.count;
      }
      const auto middle = std::find_if(part.begin(), part.end(),
          [&](const Column & column) {return column.key[axis] >= cut;});
      open.emplace_back(middle, part.end());
      open.emplace_back(part.begin(), middle);
    }
    return done;
  }

  void load(const std::vector<Column> & tile, MapChangeEvidence & evidence)
  {
    evidence.low_ = {std::numeric_limits<int>::max(), std::numeric_limits<int>::max()};
    evidence.high_ = {std::numeric_limits<int>::min(), std::numeric_limits<int>::min()};
    for (const auto & column : tile) {
      for (std::size_t axis = 0; axis < 2; ++axis) {
        const int first = column.key[axis] * kColumnCells;
        evidence.low_[axis] = std::min(evidence.low_[axis], first);
        evidence.high_[axis] = std::max(evidence.high_[axis], first + kColumnCells - 1);
      }
      for (const auto & chunk : columns_.at(column.key).chunks) {
        for (const auto & voxel : read<Stored>(chunk.offset, chunk.count)) {
          evidence.states_.push_back({voxel.session, voxel.submap, voxel.local, voxel.center});
        }
      }
    }
    evidence.index();
  }

  // Traces the rays of a scan that can touch a voxel of the tile.
  void trace(const Scan & scan, MapChangeEvidence & evidence)
  {
    const auto from = changes::voxel(scan.origin);
    const auto touches = [&](const changes::Voxel & to) {
        for (std::size_t axis = 0; axis < 2; ++axis) {
          if (std::max(from[axis], to[axis]) + 1 < evidence.low_[axis] ||
            std::min(from[axis], to[axis]) - 1 > evidence.high_[axis])
          {
            return false;
          }
        }
        return true;
      };
    // Rays are at most 40 m long.
    constexpr int kReach = static_cast<int>(40.0 / changes::voxel_m) + 2;
    for (std::size_t axis = 0; axis < 2; ++axis) {
      if (from[axis] + kReach < evidence.low_[axis] || from[axis] - kReach > evidence.high_[axis]) {
        return;
      }
    }
    std::vector<changes::Point> rays;
    for (const auto & packed : read<std::array<float, 3>>(scan.offset, scan.count)) {
      const changes::Point point{packed[0], packed[1], packed[2]};
      if (touches(changes::voxel(point))) {
        rays.push_back(point);
      }
    }
    if (!rays.empty()) {
      evidence.observeRays(scan.origin, rays);
    }
  }

  std::string path_;
  std::size_t max_voxels_;
  std::fstream file_;
  std::int64_t end_{0};
  std::map<Key, ColumnData> columns_;
  std::vector<Scan> scans_;
};

class RefinedNewPointEvidence
{
public:
  using MaskRow = std::array<std::int64_t, 4>;

  void observe(const changes::Point & origin, const Eigen::Ref<const ChangeScan> & endpoints)
  {
    auto rays = scanEndpoints(origin, endpoints);
    if (!rays.empty()) {
      scans_.push_back({origin, std::move(rays)});
    }
  }

  std::vector<MaskRow> suppressionMask(
    const std::string & directory, const std::map<std::size_t, Eigen::Matrix4d> & capture_poses,
    const Eigen::Vector3d & sensor_in_base) const
  {
    if (scans_.size() < 3) {
      return {};
    }
    graphslam::map_store::SessionMap session;
    std::string error;
    if (!graphslam::map_store::readSession(directory, session, error)) {
      throw std::runtime_error(error);
    }
    MapChangeEvidence current({}, {});
    current.refined_ = true;
    for (const auto & [index, pose] : capture_poses) {
      if (index >= session.submaps.size()) {
        throw std::invalid_argument("new-point evidence refers to a missing submap");
      }
      current.addSubmap(0, index, session.submaps[index], pose, &sensor_in_base);
    }
    current.index();
    // Build the entire candidate index before voting, so early free space counts.
    for (const auto & scan : scans_) {
      current.observeRays(scan.origin, scan.rays);
    }
    std::vector<MaskRow> mask;
    for (const auto & state : current.states_) {
      if (state.hits < 2 || state.hits < state.misses) {
        mask.push_back({state.submap, state.local[0], state.local[1], state.local[2]});
      }
    }
    return mask;
  }

private:
  struct ScanRays
  {
    changes::Point origin;
    std::vector<changes::Point> rays;
  };

  std::vector<ScanRays> scans_;
};

// Per-session support for the new scan endpoints. Free-space votes apply from
// the first hit onward, and a hit takes precedence within the same scan.
class NewPointEvidence
{
public:
  using MaskRow = std::array<std::int64_t, 4>;

  void observe(const changes::Point & origin, const Eigen::Ref<const ChangeScan> & endpoints)
  {
    const auto rays = scanEndpoints(origin, endpoints);
    ++frame_;
    for (const auto & point : rays) {
      auto & cell = cells_[changes::voxel(point)];
      if (cell.hits++ == 0) {
        cell.representative = point;
        cell.first_hit = frame_;
      }
      cell.last_hit = frame_;
      cell.trailing_misses = 0;
    }
    for (const auto & point : rays) {
      changes::traceFree(origin, point, [&](const auto & key) {
        const auto found = cells_.find(key);
        if (found == cells_.end()) {
          return true;
        }
        auto & cell = found->second;
        if (cell.last_hit != frame_ && cell.last_miss != frame_) {
          ++cell.misses;
          ++cell.trailing_misses;
          cell.last_miss = frame_;
        }
        return true;
      });
    }
  }

  std::vector<MaskRow> suppressionMask(
    const std::string & directory, const std::map<std::size_t, Eigen::Matrix4d> & capture_poses,
    const Eigen::Vector3d & sensor_in_base) const
  {
    graphslam::map_store::SessionMap session;
    std::string error;
    if (!graphslam::map_store::readSession(directory, session, error)) {
      throw std::runtime_error(error);
    }
    std::vector<MaskRow> mask;
    // A too-short session cannot support a persistence decision.
    if (frame_ < 3) {
      return mask;
    }
    for (const auto & [index, pose] : capture_poses) {
      if (index >= session.submaps.size()) {
        throw std::invalid_argument("new-point evidence refers to a missing submap");
      }
      for (const auto & [key, centroid] : submapCentroids(session.submaps[index])) {
        const Eigen::Vector3d local = centroid.sum / centroid.count;
        if ((local - sensor_in_base).squaredNorm() > 1600.0) {
          continue;
        }
        const Eigen::Vector3d world = pose.topLeftCorner<3, 3>() * local +
          pose.topRightCorner<3, 1>();
        const changes::Point point{world.x(), world.y(), world.z()};
        if (changes::usable(point) && !supported(point)) {
          mask.push_back({static_cast<std::int64_t>(index), key[0], key[1], key[2]});
        }
      }
    }
    return mask;
  }

  // Per-cell votes for diagnostics: key; hits, misses, first and last hit frame and misses since
  // the last hit; and the first hit point (the representative).
  std::tuple<Eigen::Matrix<std::int32_t, Eigen::Dynamic, 3, Eigen::RowMajor>,
    Eigen::Matrix<std::int64_t, Eigen::Dynamic, 5, Eigen::RowMajor>,
    Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>> cells() const
  {
    Eigen::Matrix<std::int32_t, Eigen::Dynamic, 3, Eigen::RowMajor> keys(cells_.size(), 3);
    Eigen::Matrix<std::int64_t, Eigen::Dynamic, 5, Eigen::RowMajor> votes(cells_.size(), 5);
    Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor> points(cells_.size(), 3);
    Eigen::Index row = 0;
    for (const auto & [key, cell] : cells_) {
      keys.row(row) << key[0], key[1], key[2];
      votes.row(row) << cell.hits, cell.misses, cell.first_hit, cell.last_hit,
        cell.trailing_misses;
      points.row(row) << cell.representative[0], cell.representative[1], cell.representative[2];
      ++row;
    }
    return {keys, votes, points};
  }

  std::int64_t frames() const {return frame_;}

private:
  bool supported(const changes::Point & point) const
  {
    const auto key = changes::voxel(point);
    for (int x = -1; x <= 1; ++x) {
      for (int y = -1; y <= 1; ++y) {
        for (int z = -1; z <= 1; ++z) {
          const auto found = cells_.find({key[0] + x, key[1] + y, key[2] + z});
          if (found != cells_.end()) {
            const auto & cell = found->second;
            if (cell.hits >= 3 && cell.hits >= cell.misses &&
              changes::squaredDistance(point, cell.representative) <= .15 * .15)
            {
              return true;
            }
          }
        }
      }
    }
    return false;
  }

  struct State
  {
    changes::Point representative{};
    std::int64_t hits{0}, misses{0}, last_hit{-1}, last_miss{-1};
    std::int64_t first_hit{-1}, trailing_misses{0};
  };

  std::unordered_map<changes::Voxel, State, changes::VoxelHash> cells_;
  std::int64_t frame_{0};
};
}  // namespace lidarslam_core
#endif  // LIDARSLAM_CORE__PYTHON_MAP_CHANGES_HPP_
