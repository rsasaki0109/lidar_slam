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

// Moved from graph_slam_ros_adapter.cpp (saveGridDividedMap, saveStreamedMap, saveDownsampledMap,
// assembleSavedMap, moveSubmapCloud) so that the offline pipeline writes the same bundle; the
// steps and their order are unchanged.

#include "graph_based_slam/map_export.hpp"

#include <pcl/common/transforms.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "graph_based_slam/point_spool.hpp"
#include "graph_based_slam/voxel_grid_overflow.hpp"

namespace graphslam
{
namespace map_export
{

map_saver::GridConfig MapExportConfig::gridConfig() const
{
  map_saver::GridConfig result;
  result.grid_size_x = map_grid_size_x;
  result.grid_size_y = map_grid_size_y;
  return result;
}

namespace
{

void startMapFiles(
  std::size_t map_points, std::size_t downsampled_points, const std::string & save_dir,
  const MapExportConfig & config, ports::MapOutputPort & output, const MapExportLog & log)
{
  // Create output directory (clean existing PCD files to prevent orphans)
  const std::string out_dir = save_dir + "/pointcloud_map";
  output.prepareDirectory(out_dir);
  output.removeByExtension(out_dir, {".pcd", ".yaml"});
  log.line(map_saver::downsampleLogLine(map_points, downsampled_points, config.map_leaf_size));
}

// The files of a downsampled map of `count` points, which `read` gives in pieces. `map`: the same
// map when it is in memory (needed for map_export_formats), else null.
void saveMapFiles(
  std::size_t count, const ports::MapOutputPort::MapPointReader & read,
  const std::string & save_dir, const MapExportConfig & config, const ProjectorOrigin & origin,
  ports::MapOutputPort & output, const MapExportLog & log, const MapCloud * map)
{
  const std::string out_dir = save_dir + "/pointcloud_map";
  std::vector<std::array<float, 4>> block(std::min<std::size_t>(count, 65536U));
  const auto each = [&](const auto & visit) {
      for (std::size_t first = 0; first < count; first += block.size()) {
        const std::size_t n = std::min(block.size(), count - first);
        read(first, n, block.data());
        for (std::size_t i = 0; i < n; ++i) {
          visit(block[i]);
        }
      }
    };

  // Compute bounding box and grid-aligned bounds (semantics pinned by
  // test_map_saver.cpp)
  std::array<float, 2> min_pt, max_pt;
  min_pt.fill(std::numeric_limits<float>::max());
  max_pt.fill(std::numeric_limits<float>::lowest());
  each([&](const std::array<float, 4> & p) {
      if (std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2])) {
        for (int axis = 0; axis < 2; ++axis) {
          min_pt[axis] = std::min(min_pt[axis], p[axis]);
          max_pt[axis] = std::max(max_pt[axis], p[axis]);
        }
      }
    });
  const map_saver::GridConfig grid_config = config.gridConfig();
  const map_saver::GridBounds grid_bounds =
    map_saver::computeGridBounds(min_pt[0], min_pt[1], max_pt[0], max_pt[1], grid_config);
  const auto cell_of = [&](const std::array<float, 4> & p) {
      return map_saver::cellIndexFor(p[0], p[1], grid_bounds, grid_config);
    };

  // The points of each grid cell, counted first: the map is then read once for every group of
  // cells with about two million points, and their clouds (points in map order) are written.
  std::map<std::pair<int, int>, std::size_t> cell_points;
  each([&](const std::array<float, 4> & p) {++cell_points[cell_of(p)];});

  // Save each grid cell as PCD and build the Autoware pointcloud_map_loader
  // metadata (content produced in map_saver.hpp)
  std::ostringstream meta;
  meta << map_saver::metadataHeader(grid_config);
  constexpr std::size_t kGroupPoints = 2000000U;
  int saved = 0;
  for (auto next = cell_points.begin(); next != cell_points.end(); ) {
    std::map<std::pair<int, int>, MapCloud> group;
    for (std::size_t points = 0; next != cell_points.end() &&
      (group.empty() || points + next->second <= kGroupPoints); ++next)
    {
      points += next->second;
      group[next->first].reserve(next->second);
    }
    each([&](const std::array<float, 4> & p) {
        const auto found = group.find(cell_of(p));
        if (found != group.end()) {
          found->second.push_back(map_saver::toMapPoint(p));
        }
      });
    for (auto & [key, cloud] : group) {
      const map_saver::CellFile cell = map_saver::makeCellFile(key, grid_bounds, grid_config);
      output.writeMapCloud(out_dir + "/" + cell.filename, cloud);
      meta << map_saver::metadataEntry(cell);
      saved++;
      cloud = MapCloud();
    }
  }
  output.writeBytes(out_dir + "/pointcloud_map_metadata.yaml", meta.str());

  // Also save the full map as a single PCD for convenience
  if (map != nullptr) {
    output.writeMapCloud(save_dir + "/map.pcd", *map);
    writeExtraMapFormats(*map, save_dir, config, origin, output, log);
  } else {
    output.writeMapPoints(save_dir + "/map.pcd", count, read);
  }

  log.line(map_saver::savedMapLogLine(saved, grid_config, out_dir));
  log.line("Total points: " + std::to_string(count));
  log.line("Metadata: " + out_dir + "/pointcloud_map_metadata.yaml");

  // Always emit map_projector_info.yaml so Autoware can load pointcloud-only maps.
  std::string proj_file = save_dir + "/map_projector_info.yaml";
  output.writeBytes(
    proj_file, map_saver::projectorInfoYaml(origin.set, origin.latitude, origin.longitude));
  log.line(map_saver::projectorInfoLogLine(origin.set, proj_file));
}

}  // namespace

void transformSubmapCloud(
  const SubmapCloudLoader & load, const std::vector<Eigen::Isometry3d> & poses, std::size_t i,
  pcl::PointCloud<pcl::PointXYZI> & transformed)
{
  // As doPoseAdjustment moves a submap cloud into the map.
  const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ptr = load(i);
  const Eigen::Affine3d se3(poses[i].matrix());
  pcl::transformPointCloud(*cloud_ptr, transformed, se3.matrix().cast<float>());
}

MapCloud::Ptr assembleMap(
  const SubmapCloudLoader & load, const std::vector<Eigen::Isometry3d> & poses,
  std::size_t map_points)
{
  // As doPoseAdjustment assembles a map it only saves.
  MapCloud::Ptr map(new MapCloud);
  map->reserve(map_points);
  pcl::PointCloud<pcl::PointXYZI> transformed;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    transformSubmapCloud(load, poses, i, transformed);
    for (const auto & p : transformed.points) {
      map->points.emplace_back(p);
    }
    map->width = static_cast<std::uint32_t>(map->size());
    map->height = 1;
    map->is_dense = map->is_dense && transformed.is_dense;
  }
  return map;
}

void saveGridDividedMap(
  MapCloud::Ptr map, const std::string & save_dir, const MapExportConfig & config,
  const ProjectorOrigin & origin, ports::MapOutputPort & output, const MapExportLog & log)
{
  if (map->empty()) {
    log.line("Map is empty, skipping save.");
    return;
  }

  // Downsample the map, then free the full map: everything below uses the downsampled one.
  // MapPoint clouds give the same points and files as PointXYZI ones (map_point.hpp).
  MapCloud::Ptr downsampled(new MapCloud);
  const std::size_t map_points = map->size();
  const float leaf_size = static_cast<float>(config.map_leaf_size);
  if (map_saver::voxelGridWouldCopyInput(*map, leaf_size)) {
    // VoxelGrid would only copy the map (32-bit voxel index overflow): downsample it in parts.
    std::ostringstream message;
    message << "[map save] map too large for VoxelGrid's 32-bit voxel indices at leaf " <<
      leaf_size << " m; downsampling it in parts";
    log.line(message.str());
    map_saver::voxelGridFilterInParts(*map, leaf_size, *downsampled);
  } else {
    map_saver::voxelGridFilter(map, leaf_size, *downsampled);
  }
  map.reset();
  saveDownsampledMap(std::move(downsampled), map_points, save_dir, config, origin, output, log);
}

void saveStreamedMap(
  const SubmapCloudLoader & load, const std::vector<Eigen::Isometry3d> & poses,
  std::size_t map_points, const std::string & save_dir, const MapExportConfig & config,
  const ProjectorOrigin & origin, ports::MapOutputPort & output, const MapExportLog & log)
{
  const std::size_t points_per_pass =
    static_cast<std::size_t>(config.map_save_points_per_pass);
  if (map_points <= points_per_pass) {
    // The map fits in one pass: assembled and downsampled with one VoxelGrid as before, which
    // takes less memory than a pass (and gives the same bytes).
    saveGridDividedMap(
      assembleMap(load, poses, map_points), save_dir, config, origin, output, log);
    return;
  }
  // Without the options that work on the whole map, the downsampled one goes to a temporary file
  // where the output has room for that.
  const bool whole = config.use_planar_map_filter || !config.map_export_formats.empty();
  const std::string scratch = output.scratchDirectory(save_dir);
  map_saver::PointSpool spool(whole ? std::string() : scratch);
  MapCloud::Ptr downsampled(new MapCloud);
  const std::function<void(const MapPoint &)> keep = [&](const MapPoint & point) {
      if (whole) {
        downsampled->push_back(point);
      } else {
        spool.push(point);
      }
    };
  const std::size_t passes = map_saver::voxelGridFilterStreamed(
    poses.size(),
    [&](std::size_t i, MapCloud & part) {
      pcl::PointCloud<pcl::PointXYZI> transformed;
      transformSubmapCloud(load, poses, i, transformed);
      part.points.reserve(transformed.size());
      for (const auto & p : transformed.points) {
        part.points.emplace_back(p);
      }
    },
    static_cast<float>(config.map_leaf_size), points_per_pass, scratch, keep);
  std::ostringstream message;
  message << "[map save] " << map_points << " points downsampled without assembling the map, in " <<
    passes << " passes of at most " << points_per_pass << " points";
  log.line(message.str());
  if (!whole) {
    startMapFiles(map_points, spool.size(), save_dir, config, output, log);
    saveMapFiles(
      spool.size(),
      [&spool](std::size_t first, std::size_t count, std::array<float, 4> * out) {
        spool.read(first, count, out);
      }, save_dir, config, origin, output, log, nullptr);
    return;
  }
  saveDownsampledMap(std::move(downsampled), map_points, save_dir, config, origin, output, log);
}

void saveDownsampledMap(
  MapCloud::Ptr downsampled, std::size_t map_points, const std::string & save_dir,
  const MapExportConfig & config, const ProjectorOrigin & origin,
  ports::MapOutputPort & output, const MapExportLog & log)
{
  startMapFiles(map_points, downsampled->size(), save_dir, config, output, log);

  // Apply map-quality refinement to the same leaf-sized point set that is
  // exported and evaluated. Filtering before this VoxelGrid changes local
  // covariance according to raw submap sampling density and does not match
  // the saved-map contract.
  if (config.use_planar_map_filter) {
    const auto filter_result =
      buildPlanarMapFilteredMap(toPointXYZICloud(*downsampled), config.planar_map_filter);
    downsampled = toMapCloud(*filter_result.cloud);
    std::ostringstream message;
    message << "Planar map filter: input_points " << filter_result.stats.input_points <<
      ", finite " << filter_result.stats.finite_points << ", planar_voxels " <<
      filter_result.stats.planar_voxels << "/" << filter_result.stats.voxel_count <<
      ", supported_points " << filter_result.stats.supported_points << ", output_points " <<
      filter_result.stats.output_points << ", fallback " <<
      (filter_result.stats.fallback_to_input ? "true" : "false");
    log.info(message.str());
  }

  const MapCloud & map = *downsampled;
  saveMapFiles(
    map.size(), [&map](std::size_t first, std::size_t count, std::array<float, 4> * out) {
      for (std::size_t i = 0; i < count; ++i) {
        out[i] = map_saver::toRecord(map.points[first + i]);
      }
    }, save_dir, config, origin, output, log, &map);
}

void writeExtraMapFormats(
  const MapCloud & map, const std::string & save_dir, const MapExportConfig & config,
  const ProjectorOrigin & origin, ports::MapOutputPort & output, const MapExportLog & log)
{
  const map_formats::ParsedFormats parsed =
    map_formats::parseMapFileFormats(config.map_export_formats);
  for (const std::string & error : parsed.errors) {
    log.line("[map save] map_export_formats: " + error + ", skipped");
  }
  map_formats::LasOptions las_options;
  las_options.scale = config.map_export_las_scale;
  las_options.origin_set = origin.set;
  las_options.origin_latitude = origin.latitude;
  las_options.origin_longitude = origin.longitude;
  const map_formats::PointAt point_at = [&map](std::size_t i) {
      const MapPoint & p = map.points[i];
      return map_formats::XyziPoint{p.x, p.y, p.z, p.intensity};
    };
  for (const map_formats::MapFileFormat format : parsed.formats) {
    const std::string path = save_dir + "/map" + map_formats::formatExtension(format);
    const map_formats::EncodeResult encoded =
      map_formats::encode(format, map.size(), point_at, las_options);
    if (!encoded.ok) {
      log.line("[map save] could not write " + path + ": " + encoded.error);
      continue;
    }
    if (!output.writeBytes(path, encoded.bytes)) {
      log.line("[map save] could not write " + path);
      continue;
    }
    log.line(
      "Saved " + path + " (" + std::to_string(encoded.points_written) + " points)");
  }
}

floor_segmentation::FloorSegmentation writeFloorMaps(
  const SubmapCloudLoader & load, const std::vector<Eigen::Isometry3d> & poses,
  const std::string & save_dir, const MapExportConfig & config,
  ports::MapOutputPort & output, const MapExportLog & log,
  const std::vector<double> & height_observations)
{
  floor_segmentation::FloorSegmentation segmentation;
  if (!config.save_floor_maps || poses.empty()) {
    return segmentation;
  }
  const bool use_heights = height_observations.size() == poses.size();
  std::vector<Eigen::Vector3d> positions;
  positions.reserve(poses.size());
  for (std::size_t i = 0; i < poses.size(); ++i) {
    Eigen::Vector3d p = poses[i].translation();
    if (use_heights) {
      p.z() = poses[0].translation().z() + (height_observations[i] - height_observations[0]);
    }
    positions.push_back(p);
  }
  segmentation = floor_segmentation::segmentFloors(positions, config.floor_segmentation);

  const std::string floors_dir = save_dir + "/floors";
  output.prepareDirectory(floors_dir);
  output.removeByExtension(floors_dir, {".pcd"});
  const float leaf_size = static_cast<float>(config.map_leaf_size);
  const std::vector<std::vector<int>> per_level =
    floor_segmentation::keyframesPerLevel(segmentation);
  std::ostringstream files;
  files << "files:\n";
  for (std::size_t level = 0; level < per_level.size(); ++level) {
    MapCloud::Ptr floor_map(new MapCloud);
    pcl::PointCloud<pcl::PointXYZI> transformed;
    for (const int i : per_level[level]) {
      transformSubmapCloud(load, poses, static_cast<std::size_t>(i), transformed);
      for (const auto & p : transformed.points) {
        floor_map->points.emplace_back(p);
      }
    }
    floor_map->width = static_cast<std::uint32_t>(floor_map->size());
    floor_map->height = 1;
    if (floor_map->empty()) {
      continue;
    }
    MapCloud downsampled;
    if (map_saver::voxelGridWouldCopyInput(*floor_map, leaf_size)) {
      map_saver::voxelGridFilterInParts(*floor_map, leaf_size, downsampled);
    } else {
      map_saver::voxelGridFilter(floor_map, leaf_size, downsampled);
    }
    std::ostringstream name;
    name << "floor_" << std::setw(3) << std::setfill('0') << level << ".pcd";
    output.writeMapCloud(floors_dir + "/" + name.str(), downsampled);
    files << "  - {id: " << level << ", file: floors/" << name.str() << ", submaps: " <<
      per_level[level].size() << ", points: " << downsampled.size() << "}\n";
  }
  output.writeBytes(
    save_dir + "/floors.yaml",
    floor_segmentation::formatFloorReportYaml(segmentation) + files.str());
  std::ostringstream message;
  message << "[map save] floors: " << segmentation.levels.size() << " level(s), " <<
    segmentation.transitions.size() << " transition(s) from " <<
    (use_heights ? "barometric" : "pose") << " heights; wrote " << floors_dir;
  log.line(message.str());
  return segmentation;
}

map_saver::BundleManifest bundleManifest(
  const MapExportConfig & config, const std::string & frame_id, std::size_t submap_count,
  std::size_t loop_edge_count)
{
  map_saver::BundleManifest manifest;
  manifest.frame_id = frame_id.empty() ? "map" : frame_id;
  manifest.submap_count = submap_count;
  manifest.loop_edge_count = loop_edge_count;
  manifest.map_leaf_size = config.map_leaf_size;
  manifest.grid_size_x = config.map_grid_size_x;
  manifest.grid_size_y = config.map_grid_size_y;
  manifest.dynamic_object_filter = config.use_dynamic_object_filter;
  manifest.planar_map_filter = config.use_planar_map_filter;
  manifest.planar_map_filter_voxel_size = config.planar_map_filter.voxel_size;
  manifest.planar_map_filter_min_neighbors = config.planar_map_filter.min_neighbors;
  manifest.planar_map_filter_max_small_eigenvalue_ratio =
    config.planar_map_filter.max_small_eigenvalue_ratio;
  manifest.planar_map_filter_min_middle_eigenvalue_ratio =
    config.planar_map_filter.min_middle_eigenvalue_ratio;
  manifest.planar_map_filter_min_retained_ratio = config.planar_map_filter.min_retained_ratio;
  return manifest;
}

void writeBundle(
  const SubmapCloudLoader & load, const std::vector<Eigen::Isometry3d> & poses,
  std::size_t map_points, std::size_t loop_edge_count, const std::string & pose_graph_g2o,
  const std::string & save_dir, const MapExportConfig & config, const ProjectorOrigin & origin,
  ports::MapOutputPort & output, const MapExportLog & log,
  const std::vector<double> & height_observations)
{
  output.prepareDirectory(save_dir);
  if (!pose_graph_g2o.empty()) {
    output.writeBytes(save_dir + "/pose_graph.g2o", pose_graph_g2o);
  }
  if (config.use_dynamic_object_filter) {
    // As the live node: the assembled map, or the dynamic-filtered one when it is not empty.
    std::vector<TimedSubmapCloud> submaps;
    MapCloud::Ptr map = assembleMap(load, poses, map_points);
    for (std::size_t i = 0; i < poses.size(); ++i) {
      pcl::PointCloud<pcl::PointXYZI>::Ptr transformed(new pcl::PointCloud<pcl::PointXYZI>);
      transformSubmapCloud(load, poses, i, *transformed);
      const Eigen::Vector3d position = poses[i].translation();
      submaps.push_back(TimedSubmapCloud{static_cast<int>(i), position, transformed});
    }
    const auto filter_result = buildDynamicObjectFilteredMap(submaps, config.dynamic_object_filter);
    if (!filter_result.cloud->empty()) {
      map = toMapCloud(*filter_result.cloud);
    }
    submaps.clear();
    saveGridDividedMap(std::move(map), save_dir, config, origin, output, log);
  } else if (config.map_save_points_per_pass > 0) {
    saveStreamedMap(load, poses, map_points, save_dir, config, origin, output, log);
  } else {
    saveGridDividedMap(
      assembleMap(load, poses, map_points), save_dir, config, origin, output, log);
  }
  writeFloorMaps(load, poses, save_dir, config, output, log, height_observations);
  output.writeBytes(
    save_dir + "/map_bundle.yaml",
    map_saver::bundleManifestYaml(bundleManifest(config, "map", poses.size(), loop_edge_count)));
}

}  // namespace map_export
}  // namespace graphslam
