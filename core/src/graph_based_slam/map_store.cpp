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
//  * Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in
//    the documentation and/or other materials provided with the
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

#include "graph_based_slam/map_store.hpp"
#include "graph_based_slam/map_change_evidence.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <memory>
#include <mutex>
#include <ostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "graph_based_slam/pointcloud2_conversion.hpp"
#include "filesystem_io_ports.hpp"

namespace graphslam
{
namespace map_store
{
namespace
{

constexpr char kMagic[8] = {'L', 'S', 'S', 'U', 'B', 'M', 'A', 'P'};
constexpr std::uint32_t kVersion = 1U;

class Writer
{
public:
  explicit Writer(std::ostream & out)
  : out_(out) {}

  template<typename T>
  void put(const T & value)
  {
    out_.write(reinterpret_cast<const char *>(&value), sizeof(T));
  }
  void putBytes(const void * data, std::size_t size)
  {
    put(static_cast<std::uint64_t>(size));
    out_.write(static_cast<const char *>(data), static_cast<std::streamsize>(size));
  }
  void putPose(const Eigen::Isometry3d & pose)
  {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 4; ++c) {
        put(pose.matrix()(r, c));
      }
    }
  }

private:
  std::ostream & out_;
};

// A length-prefixed byte string left in the file.
struct ByteRange
{
  std::uint64_t offset {0U};
  std::size_t size {0U};
};

// submaps.bin, open for reading. Not thread-safe by itself: the scans of one session are read
// under the mutex.
class SessionFile
{
public:
  explicit SessionFile(const std::string & path)
  : in_(path, std::ios::binary | std::ios::ate)
  {
    if (in_) {
      size_ = static_cast<std::uint64_t>(in_.tellg());
      in_.seekg(0);
    }
  }
  bool open() const {return in_.is_open();}

  template<typename T>
  T get()
  {
    T value;
    read(&value, sizeof(T));
    return value;
  }
  std::string getString()
  {
    std::string value(checkedSize(), '\0');
    read(&value[0], value.size());
    return value;
  }
  ByteRange skipBytes()
  {
    const std::size_t size = checkedSize();
    const ByteRange range{at_, size};
    at_ += size;
    in_.seekg(static_cast<std::streamoff>(at_));
    return range;
  }
  Eigen::Isometry3d getPose()
  {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 4; ++c) {
        pose.matrix()(r, c) = get<double>();
      }
    }
    return pose;
  }
  bool done() const {return at_ == size_;}

  std::vector<std::uint8_t> bytes(const ByteRange & range)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::uint8_t> value(range.size);
    in_.clear();
    in_.seekg(static_cast<std::streamoff>(range.offset));
    in_.read(
      reinterpret_cast<char *>(value.data()), static_cast<std::streamsize>(value.size()));
    if (!in_) {
      throw std::runtime_error("cannot read a scan of submaps.bin");
    }
    return value;
  }

private:
  void need(std::uint64_t size) const
  {
    if (size > size_ - at_) {
      throw std::runtime_error("submaps.bin ends early");
    }
  }
  std::size_t checkedSize()
  {
    const auto size = get<std::uint64_t>();
    need(size);
    return static_cast<std::size_t>(size);
  }
  void read(void * out, std::size_t size)
  {
    need(size);
    in_.read(static_cast<char *>(out), static_cast<std::streamsize>(size));
    if (!in_) {
      throw std::runtime_error("submaps.bin cannot be read");
    }
    at_ += size;
  }

  std::ifstream in_;
  std::mutex mutex_;
  std::uint64_t size_ {0U};
  std::uint64_t at_ {0U};
};

bool writeFile(
  const std::string & path, const std::function<void(std::ostream &)> & write, std::string & error)
{
  const std::string temporary = path + ".tmp";
  {
    std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
    write(out);
    out.flush();
    if (!out) {
      error = "cannot write " + temporary;
      return false;
    }
  }
  std::error_code code;
  std::filesystem::rename(temporary, path, code);
  if (code) {
    error = "cannot rename " + temporary + ": " + code.message();
    return false;
  }
  return true;
}

}  // namespace

bool writeSession(const SessionMap & session, const std::string & directory, std::string & error)
{
  std::error_code code;
  std::filesystem::create_directories(directory, code);
  if (code) {
    error = "cannot create " + directory + ": " + code.message();
    return false;
  }
  const auto writeSubmaps = [&session](std::ostream & out) {
      Writer w(out);
      out.write(kMagic, sizeof(kMagic));
      w.put(kVersion);
      w.put(static_cast<std::uint8_t>(session.origin.set ? 1 : 0));
      w.put(session.origin.latitude);
      w.put(session.origin.longitude);
      w.put(static_cast<std::uint64_t>(session.loop_edge_count));
      w.put(static_cast<std::uint64_t>(session.submaps.size()));
      for (const StoredSubmap & submap : session.submaps) {
        const std::shared_ptr<const StoredCloud> cloud = storedCloud(submap);
        const msg::PointCloud2 & m = cloud->message;
        w.put(submap.stamp_sec);
        w.putPose(submap.odometry_pose);
        w.putPose(submap.pose);
        w.put(m.header.stamp.sec);
        w.put(m.header.stamp.nanosec);
        w.putBytes(m.header.frame_id.data(), m.header.frame_id.size());
        w.put(m.height);
        w.put(m.width);
        w.put(static_cast<std::uint32_t>(m.fields.size()));
        for (const msg::PointField & field : m.fields) {
          w.putBytes(field.name.data(), field.name.size());
          w.put(field.offset);
          w.put(field.datatype);
          w.put(field.count);
        }
        w.put(static_cast<std::uint8_t>(m.is_bigendian ? 1 : 0));
        w.put(m.point_step);
        w.put(m.row_step);
        w.put(static_cast<std::uint8_t>(m.is_dense ? 1 : 0));
        w.put(cloud->quantization_step);
        w.putBytes(cloud->compressed.data(), cloud->compressed.size());
        w.putBytes(m.data.data(), m.data.size());
      }
    };
  try {
    if (!writeFile(directory + "/submaps.bin", writeSubmaps, error)) {
      return false;
    }
  } catch (const std::exception & e) {
    error = e.what();
    std::filesystem::remove(directory + "/submaps.bin.tmp", code);
    return false;
  }
  const std::string g2o = directory + "/pose_graph.g2o";
  if (!session.pose_graph_g2o.empty()) {
    return writeFile(
      g2o, [&session](std::ostream & out) {out << session.pose_graph_g2o;}, error);
  }
  std::filesystem::remove(g2o, code);
  return true;
}

bool readSession(const std::string & directory, SessionMap & session, std::string & error)
{
  session = SessionMap();
  const std::string path = directory + "/submaps.bin";
  const auto file = std::make_shared<SessionFile>(path);
  if (!file->open()) {
    error = "cannot read " + path;
    return false;
  }
  try {
    SessionFile & r = *file;
    for (const char expected : kMagic) {
      if (r.done() || r.get<char>() != expected) {
        throw std::runtime_error("not a submaps.bin");
      }
    }
    const auto version = r.get<std::uint32_t>();
    if (version != kVersion) {
      throw std::runtime_error("unsupported version " + std::to_string(version));
    }
    session.origin.set = r.get<std::uint8_t>() != 0U;
    session.origin.latitude = r.get<double>();
    session.origin.longitude = r.get<double>();
    session.loop_edge_count = static_cast<std::size_t>(r.get<std::uint64_t>());
    const auto count = static_cast<std::size_t>(r.get<std::uint64_t>());
    session.submaps.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      StoredSubmap submap;
      auto header = std::make_shared<StoredCloud>();
      msg::PointCloud2 & m = header->message;
      submap.stamp_sec = r.get<double>();
      submap.odometry_pose = r.getPose();
      submap.pose = r.getPose();
      m.header.stamp.sec = r.get<std::int32_t>();
      m.header.stamp.nanosec = r.get<std::uint32_t>();
      m.header.frame_id = r.getString();
      m.height = r.get<std::uint32_t>();
      m.width = r.get<std::uint32_t>();
      m.fields.resize(r.get<std::uint32_t>());
      for (msg::PointField & field : m.fields) {
        field.name = r.getString();
        field.offset = r.get<std::uint32_t>();
        field.datatype = r.get<std::uint8_t>();
        field.count = r.get<std::uint32_t>();
      }
      m.is_bigendian = r.get<std::uint8_t>() != 0U;
      m.point_step = r.get<std::uint32_t>();
      m.row_step = r.get<std::uint32_t>();
      m.is_dense = r.get<std::uint8_t>() != 0U;
      header->quantization_step = r.get<double>();
      const ByteRange compressed = r.skipBytes();
      const ByteRange data = r.skipBytes();
      submap.points = static_cast<std::size_t>(m.width) * m.height;
      submap.load = [file, header, compressed, data]() {
          auto cloud = std::make_shared<StoredCloud>(*header);
          cloud->compressed = file->bytes(compressed);
          cloud->message.data = file->bytes(data);
          return cloud;
        };
      session.submaps.push_back(std::move(submap));
    }
    if (!r.done()) {
      throw std::runtime_error("trailing bytes");
    }
  } catch (const std::exception & e) {
    error = path + ": " + e.what();
    return false;
  }
  std::ifstream g2o(directory + "/pose_graph.g2o", std::ios::binary);
  if (g2o) {
    session.pose_graph_g2o.assign(
      (std::istreambuf_iterator<char>(g2o)), std::istreambuf_iterator<char>());
  }
  return true;
}

std::shared_ptr<const StoredCloud> storedCloud(const StoredSubmap & submap)
{
  std::shared_ptr<const StoredCloud> cloud = submap.cloud;
  if (!cloud && submap.load) {
    cloud = submap.load();
  }
  if (!cloud) {
    throw std::runtime_error("a submap has no cloud");
  }
  return cloud;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr submapCloud(const StoredSubmap & submap)
{
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
  const std::shared_ptr<const StoredCloud> stored = storedCloud(submap);
  pointcloud2_conversion::fromRosMsgPointXYZI(cloud_compression::restore(*stored), *cloud);
  return cloud;
}

void exportBundle(
  const std::vector<SessionMap> & sessions, const map_export::MapExportConfig & config,
  const std::string & save_dir, const map_export::MapExportLog & log)
{
  exportBundle(sessions, config, save_dir, log, {});
}

void exportBundle(
  const std::vector<SessionMap> & sessions, const map_export::MapExportConfig & config,
  const std::string & save_dir, const map_export::MapExportLog & log,
  const RemovedVoxels & removed, const StoreFrameEdits & edits)
{
  if (!removed.empty() && removed.size() != sessions.size()) {
    throw std::invalid_argument("expected one removal mask per exported session");
  }
  std::vector<const StoredSubmap *> submaps;
  std::vector<const VoxelSet *> masks;
  std::vector<Eigen::Isometry3d> poses;
  std::size_t map_points = 0U;
  std::size_t loop_edges = 0U;
  for (std::size_t i = 0; i < sessions.size(); ++i) {
    const auto & session = sessions[i];
    loop_edges += session.loop_edge_count;
    for (std::size_t j = 0; j < session.submaps.size(); ++j) {
      const auto & submap = session.submaps[j];
      const VoxelSet * mask = nullptr;
      if (!removed.empty()) {
        const auto found = removed[i].find(j);
        if (found != removed[i].end() && !found->second.empty()) {
          mask = &found->second;
        }
      }
      masks.push_back(mask);
      submaps.push_back(&submap);
      poses.push_back(submap.pose);
      map_points += submap.points;
    }
  }
  const map_export::SubmapCloudLoader load = [&submaps, &masks, &poses, &edits](std::size_t i) {
      auto cloud = submapCloud(*submaps[i]);
      if (!edits.empty()) {
        const auto * mask = masks[i];
        const Eigen::Isometry3d & pose = poses[i];
        cloud->points.erase(std::remove_if(cloud->points.begin(), cloud->points.end(),
          [mask, &pose, &edits](const auto & point) {
            const PointState state = pointState(point, mask, pose, edits);
            return state == PointState::removed_by_evidence ||
                   state == PointState::removed_by_edit;
            }), cloud->points.end());
        cloud->width = cloud->points.size();
        cloud->height = 1U;
      } else if (const auto * mask = masks[i]) {
        cloud->points.erase(std::remove_if(cloud->points.begin(), cloud->points.end(),
          [mask](const auto & point) {
            const map_change::Point xyz{point.x, point.y, point.z};
            return map_change::usable(xyz) && mask->count(map_change::voxel(xyz)) > 0;
            }), cloud->points.end());
        cloud->width = cloud->points.size();
        cloud->height = 1U;
      }
      return cloud;
    };
  const map_export::ProjectorOrigin origin =
    sessions.empty() ? map_export::ProjectorOrigin() : sessions.front().origin;
  const std::string g2o = sessions.size() == 1U ? sessions.front().pose_graph_g2o : std::string();
  adapters::FilesystemMapOutput output;
  map_export::writeBundle(load, poses, map_points, loop_edges, g2o, save_dir, config, origin,
    output, log);
}

std::array<int, 3> storeFrameVoxel(const pcl::PointXYZI & point, const Eigen::Isometry3d & pose)
{
  const Eigen::Vector3d world = pose * Eigen::Vector3d(point.x, point.y, point.z);
  return map_change::voxel({world.x(), world.y(), world.z()});
}

PointState pointState(
  const pcl::PointXYZI & point, const VoxelSet * mask,
  const Eigen::Isometry3d & pose, const StoreFrameEdits & edits)
{
  const map_change::Point xyz{point.x, point.y, point.z};
  if (!map_change::usable(xyz)) {
    return PointState::kept;
  }
  const bool masked = mask != nullptr && mask->count(map_change::voxel(xyz)) > 0;
  if (!edits.empty()) {
    const map_change::Voxel cell = storeFrameVoxel(point, pose);
    if (edits.keep.count(cell) > 0) {
      return masked ? PointState::kept_by_edit : PointState::kept;
    }
    if (edits.remove.count(cell) > 0) {
      return PointState::removed_by_edit;
    }
  }
  return masked ? PointState::removed_by_evidence : PointState::kept;
}

void forEachPoint(
  const std::vector<SessionMap> & sessions, const RemovedVoxels & removed,
  const StoreFrameEdits & edits,
  const std::function<void(
    std::size_t, std::size_t, const Eigen::Vector3f &, const std::array<int, 3> &,
    PointState)> & visit)
{
  if (!removed.empty() && removed.size() != sessions.size()) {
    throw std::invalid_argument("expected one removal mask per session");
  }
  for (std::size_t i = 0; i < sessions.size(); ++i) {
    for (std::size_t j = 0; j < sessions[i].submaps.size(); ++j) {
      const StoredSubmap & submap = sessions[i].submaps[j];
      const VoxelSet * mask = nullptr;
      if (!removed.empty()) {
        const auto found = removed[i].find(j);
        if (found != removed[i].end() && !found->second.empty()) {
          mask = &found->second;
        }
      }
      const auto cloud = submapCloud(submap);
      const Eigen::Isometry3f pose = submap.pose.cast<float>();
      for (const auto & point : cloud->points) {
        if (!map_change::usable({point.x, point.y, point.z})) {
          continue;
        }
        // The position as the map export moves it (float transform, as pcl::transformPointCloud).
        const Eigen::Vector3f world = pose * Eigen::Vector3f(point.x, point.y, point.z);
        visit(
          i, j, world, storeFrameVoxel(point, submap.pose),
          pointState(point, mask, submap.pose, edits));
      }
    }
  }
}

std::vector<submap_coverage::Coverage> storeCoverage(
  const std::vector<SessionMap> & sessions, const RemovedVoxels & removed,
  const StoreFrameEdits & edits, const SessionMap & session,
  const submap_coverage::Config & config)
{
  if (!removed.empty() && removed.size() != sessions.size()) {
    throw std::invalid_argument("expected one removal mask per session");
  }
  using Key = std::pair<std::size_t, std::size_t>;
  // A drive goes from submap to submap, so the stored ones it is compared with mostly stay the
  // same: keep the cells of the latest, and count from when each was last used.
  constexpr std::size_t kCached = 64U;
  std::map<Key, std::pair<std::size_t, submap_coverage::CellSet>> cache;
  std::size_t used = 0U;
  const auto stored = [&](const Key & key) -> const submap_coverage::CellSet & {
      auto found = cache.find(key);
      if (found == cache.end()) {
        if (cache.size() >= kCached) {
          cache.erase(
            std::min_element(
              cache.begin(), cache.end(), [](const auto & a, const auto & b) {
                return a.second.first < b.second.first;
              }));
        }
        const StoredSubmap & submap = sessions[key.first].submaps[key.second];
        const VoxelSet * mask = nullptr;
        if (!removed.empty()) {
          const auto at = removed[key.first].find(key.second);
          mask = at != removed[key.first].end() && !at->second.empty() ? &at->second : nullptr;
        }
        submap_coverage::CellSet cells(config.cell_size);
        const auto cloud = submapCloud(submap);
        for (const auto & point : cloud->points) {
          const PointState state = pointState(point, mask, submap.pose, edits);
          if (state == PointState::kept || state == PointState::kept_by_edit) {
            cells.add(submap.pose * Eigen::Vector3d(point.x, point.y, point.z));
          }
        }
        found = cache.emplace(key, std::make_pair(0U, std::move(cells))).first;
      }
      found->second.first = ++used;
      return found->second.second;
    };
  std::vector<submap_coverage::Coverage> out;
  out.reserve(session.submaps.size());
  for (const StoredSubmap & submap : session.submaps) {
    std::vector<std::pair<double, Key>> near;
    for (std::size_t i = 0; i < sessions.size(); ++i) {
      for (std::size_t j = 0; j < sessions[i].submaps.size(); ++j) {
        const double distance =
          (sessions[i].submaps[j].pose.translation() - submap.pose.translation()).norm();
        if (distance <= config.max_distance) {
          near.emplace_back(distance, Key(i, j));
        }
      }
    }
    std::sort(near.begin(), near.end());
    near.resize(
      std::min(near.size(), static_cast<std::size_t>(std::max(1, config.max_references))));
    submap_coverage::CellSet cells(config.cell_size);
    submap_coverage::CellSet kept(config.cell_size);
    for (const auto & reference : near) {
      kept.add(stored(reference.second));
    }
    const auto cloud = submapCloud(submap);
    for (const auto & point : cloud->points) {
      const Eigen::Vector3d local(point.x, point.y, point.z);
      if (local.norm() <= config.max_range &&
        pointState(point, nullptr, submap.pose, edits) != PointState::removed_by_edit)
      {
        cells.add(submap.pose * local);
      }
    }
    out.push_back(submap_coverage::evaluate(cells, kept, config));
  }
  return out;
}

bool keepSubmaps(
  const std::string & directory, const std::vector<std::size_t> & kept, std::string & error)
{
  SessionMap session;
  if (!readSession(directory, session, error)) {
    return false;
  }
  std::vector<StoredSubmap> submaps;
  submaps.reserve(kept.size());
  for (std::size_t k = 0; k < kept.size(); ++k) {
    if (kept[k] >= session.submaps.size() || (k > 0U && kept[k] <= kept[k - 1U])) {
      error = "the submaps to keep must be ascending indices of the session";
      return false;
    }
    submaps.push_back(session.submaps[kept[k]]);
  }
  session.submaps = std::move(submaps);
  return writeSession(session, directory, error);
}

bool dropVoxels(
  const std::string & directory, const RemovedVoxels::Submaps & voxels, std::string & error)
{
  SessionMap session;
  if (!readSession(directory, session, error)) {
    return false;
  }
  if (!voxels.empty() && voxels.rbegin()->first >= session.submaps.size()) {
    error = "voxels of a submap that the session does not have";
    return false;
  }
  for (const auto & [index, gone] : voxels) {
    auto & submap = session.submaps[index];
    // Each scan is read, thinned and packed again when it is written, one at a time.
    submap.load = [submap, &gone = gone]() {
        const auto stored = storedCloud(submap);
        msg::PointCloud2 message = cloud_compression::restore(*stored);
        pcl::PointCloud<pcl::PointXYZI> points;
        pointcloud2_conversion::fromRosMsgPointXYZI(message, points);
        std::size_t kept = 0;
        for (std::size_t i = 0; i < points.size(); ++i) {
          const map_change::Point xyz{points[i].x, points[i].y, points[i].z};
          if (map_change::usable(xyz) && gone.count(map_change::voxel(xyz)) > 0) {
            continue;
          }
          if (kept != i) {
            std::copy_n(
              message.data.begin() + static_cast<std::ptrdiff_t>(i * message.point_step),
              message.point_step,
              message.data.begin() + static_cast<std::ptrdiff_t>(kept * message.point_step));
          }
          ++kept;
        }
        message.data.resize(kept * message.point_step);
        message.height = 1U;
        message.width = static_cast<std::uint32_t>(kept);
        message.row_step = static_cast<std::uint32_t>(kept * message.point_step);
        return std::make_shared<const StoredCloud>(cloud_compression::storeAtStep(
                 std::move(message), stored->quantization_step));
      };
    submap.cloud = nullptr;
  }
  return writeSession(session, directory, error);
}

}  // namespace map_store
}  // namespace graphslam
