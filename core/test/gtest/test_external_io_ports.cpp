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

#include <gtest/gtest.h>

#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "filesystem_io_ports.hpp"
#include "graph_based_slam/external_io_ports.hpp"

namespace graphslam
{
namespace ports
{
namespace
{

TEST(ExternalIoPorts, RequiresEveryBoundary)
{
  ExternalIoPorts ports;
  EXPECT_THROW(ports.validate(), std::invalid_argument);
  ports.clock = std::make_shared<ManualClock>();
  ports.submap_storage = std::make_shared<InMemorySubmapStorage>();
  ports.diagnostics = std::make_shared<InMemoryDiagnostics>();
  ports.map_output = std::make_shared<InMemoryMapOutput>();
  EXPECT_NO_THROW(ports.validate());
}

TEST(ExternalIoPorts, ManualClockIsControlledByInput)
{
  ManualClock clock(12.5);
  EXPECT_DOUBLE_EQ(clock.nowSeconds(), 12.5);
  clock.set(42.25);
  EXPECT_DOUBLE_EQ(clock.nowSeconds(), 42.25);
}

TEST(ExternalIoPorts, InMemoryStorageReturnsValueSnapshots)
{
  InMemorySubmapStorage storage;
  PointCloud cloud;
  pcl::PointXYZI point;
  point.x = 1.0F;
  point.intensity = 7.0F;
  cloud.push_back(point);
  ASSERT_TRUE(storage.store(3, cloud));

  PointCloudPtr first = storage.load(3);
  ASSERT_EQ(first->size(), 1U);
  first->front().x = 99.0F;
  PointCloudPtr second = storage.load(3);
  ASSERT_EQ(second->size(), 1U);
  EXPECT_FLOAT_EQ(second->front().x, 1.0F);
  EXPECT_TRUE(storage.load(4)->empty());
  EXPECT_EQ(storage.pointCount(3), 1U);
  EXPECT_EQ(storage.pointCount(4), 0U);

  PointCloudPtr second_cloud(new PointCloud(cloud));
  second_cloud->front().x = 2.0F;
  const auto stored = storage.storeBatch({{5, second_cloud}, {-1, second_cloud}});
  ASSERT_EQ(stored.size(), 2U);
  EXPECT_TRUE(stored[0]);
  EXPECT_FALSE(stored[1]);
  EXPECT_FLOAT_EQ(storage.load(5)->front().x, 2.0F);
}

TEST(ExternalIoPorts, InMemoryDiagnosticsPreservesEmissionOrder)
{
  InMemoryDiagnostics diagnostics;
  diagnostics.emit({DiagnosticLevel::INFO, "first", "one"});
  diagnostics.emit({DiagnosticLevel::WARNING, "second", "two"});
  const auto events = diagnostics.events();
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(events[0].code, "first");
  EXPECT_EQ(events[1].code, "second");
}

TEST(ExternalIoPorts, InMemoryOutputPreservesExactArtifactBytes)
{
  InMemoryMapOutput output;
  const std::string bytes("g2o\0artifact\n", 13);
  ASSERT_TRUE(output.writeBytes("pose_graph.g2o", bytes));
  const std::string loaded = output.bytes("pose_graph.g2o");
  ASSERT_EQ(loaded.size(), bytes.size());
  EXPECT_EQ(std::memcmp(loaded.data(), bytes.data(), bytes.size()), 0);
  ASSERT_TRUE(output.appendBytes("pose_graph.g2o", "tail"));
  EXPECT_EQ(output.bytes("pose_graph.g2o"), bytes + "tail");
  ASSERT_TRUE(output.writeBytes("map/stale.yaml", "stale"));
  ASSERT_TRUE(output.writeBytes("map/keep.txt", "keep"));
  ASSERT_TRUE(output.removeByExtension("map", {".yaml"}));
  EXPECT_TRUE(output.bytes("map/stale.yaml").empty());
  EXPECT_EQ(output.bytes("map/keep.txt"), "keep");

  PointCloud cloud;
  pcl::PointXYZI point;
  point.z = 4.0F;
  cloud.push_back(point);
  ASSERT_TRUE(output.writePointCloud("map.pcd", cloud));
  ASSERT_EQ(output.pointCloud("map.pcd")->size(), 1U);
  EXPECT_FLOAT_EQ(output.pointCloud("map.pcd")->front().z, 4.0F);
}

TEST(ExternalIoPorts, FilesystemAdaptersRoundTripWithoutLeakingIntoEngine)
{
  const std::filesystem::path directory =
    std::filesystem::temp_directory_path() / "graph_slam_external_io_ports_test";
  std::filesystem::remove_all(directory);

  adapters::FilesystemMapOutput output;
  ASSERT_TRUE(output.prepareDirectory(directory.string()));
  const std::string text_path = (directory / "artifact.txt").string();
  ASSERT_TRUE(output.writeBytes(text_path, "first"));
  ASSERT_TRUE(output.appendBytes(text_path, "-second"));
  std::ifstream text_input(text_path, std::ios::binary);
  const std::string loaded_text(
    (std::istreambuf_iterator<char>(text_input)), std::istreambuf_iterator<char>());
  EXPECT_EQ(loaded_text, "first-second");

  adapters::PcdSubmapStorage storage((directory / "cache").string());
  PointCloud cloud;
  pcl::PointXYZI point;
  point.x = 3.0F;
  point.intensity = 9.0F;
  cloud.push_back(point);
  ASSERT_TRUE(storage.store(7, cloud));
  PointCloudPtr loaded_cloud = storage.load(7);
  ASSERT_EQ(loaded_cloud->size(), 1U);
  EXPECT_FLOAT_EQ(loaded_cloud->front().x, 3.0F);
  EXPECT_TRUE(storage.load(8)->empty());
  const auto batch_result = storage.storeBatch({{8, loaded_cloud}});
  ASSERT_EQ(batch_result.size(), 1U);
  EXPECT_TRUE(batch_result.front());
  EXPECT_EQ(storage.load(8)->size(), 1U);
  EXPECT_EQ(storage.pointCount(7), 1U);
  EXPECT_EQ(storage.pointCount(8), 1U);
  EXPECT_EQ(storage.pointCount(9), 0U);

  // A later run on the same directory never reads the clouds an earlier one left there.
  adapters::PcdSubmapStorage next_run((directory / "cache").string());
  EXPECT_TRUE(next_run.load(7)->empty());
  ASSERT_TRUE(next_run.store(7, cloud));
  EXPECT_EQ(next_run.load(7)->size(), 1U);

  ASSERT_TRUE(output.writeBytes((directory / "stale.yaml").string(), "stale"));
  ASSERT_TRUE(output.writeBytes((directory / "keep.txt").string(), "keep"));
  ASSERT_TRUE(output.removeByExtension(directory.string(), {".yaml"}));
  EXPECT_FALSE(std::filesystem::exists(directory / "stale.yaml"));
  EXPECT_TRUE(std::filesystem::exists(directory / "keep.txt"));
  std::filesystem::remove_all(directory);
}

TEST(ExternalIoPorts, MapCloudIsWrittenAsThePointXYZICloudWithTheSamePoints)
{
  const std::filesystem::path directory =
    std::filesystem::temp_directory_path() / "graph_slam_external_io_ports_map_cloud_test";
  std::filesystem::remove_all(directory);
  PointCloud cloud;
  for (int i = 0; i < 1000; ++i) {
    pcl::PointXYZI point;
    point.x = 0.37F * static_cast<float>(i);
    point.y = -1.5F + 0.01F * static_cast<float>(i % 17);
    point.z = 2.0F / static_cast<float>(i + 1);
    point.intensity = static_cast<float>(i % 256);
    cloud.push_back(point);
  }
  const MapCloud::Ptr map_cloud = toMapCloud(cloud);

  adapters::FilesystemMapOutput output;
  const std::string xyzi_path = (directory / "xyzi.pcd").string();
  const std::string map_path = (directory / "map.pcd").string();
  ASSERT_TRUE(output.writePointCloud(xyzi_path, cloud));
  ASSERT_TRUE(output.writeMapCloud(map_path, *map_cloud));
  const auto bytes = [](const std::string & path) {
      std::ifstream input(path, std::ios::binary);
      return std::string(
        (std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    };
  EXPECT_FALSE(bytes(xyzi_path).empty());
  EXPECT_EQ(bytes(xyzi_path), bytes(map_path));

  InMemoryMapOutput memory;
  ASSERT_TRUE(memory.writeMapCloud("map.pcd", *map_cloud));
  const PointCloudPtr stored = memory.pointCloud("map.pcd");
  ASSERT_EQ(stored->size(), cloud.size());
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    EXPECT_EQ(0, std::memcmp(&stored->points[i].x, &cloud.points[i].x, 3 * sizeof(float)));
    EXPECT_EQ(stored->points[i].intensity, cloud.points[i].intensity);
  }
  std::filesystem::remove_all(directory);
}

// A map given in pieces: the bytes of writeMapCloud() while it is small; compressed in pieces when
// it is large, with the same header and points.
TEST(ExternalIoPorts, MapPointsGivenInPiecesAreTheCloud)
{
  const std::filesystem::path directory =
    std::filesystem::path(::testing::TempDir()) / "external_io_map_points";
  std::filesystem::remove_all(directory);
  adapters::FilesystemMapOutput output;
  const auto bytes = [](const std::filesystem::path & path) {
      std::ifstream input(path, std::ios::binary);
      return std::string(
        (std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    };
  for (const std::size_t count : {std::size_t{0}, std::size_t{70000}, std::size_t{2500000}}) {
    MapCloud cloud;
    cloud.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      MapPoint p;
      p.x = 0.37F * static_cast<float>(i % 1000);
      p.y = -1.5F + 0.01F * static_cast<float>(i % 17);
      p.z = 2.0F / static_cast<float>(i + 1);
      p.intensity = static_cast<float>(i % 256);
      cloud.push_back(p);
    }
    cloud.height = 1;  // of an empty cloud too, as the map saving gives it
    const auto read = [&cloud](std::size_t first, std::size_t n, std::array<float, 4> * out) {
        for (std::size_t i = 0; i < n; ++i) {
          std::copy_n(cloud.points[first + i].data, 4, out[i].begin());
        }
      };
    bool whole = false;
    try {
      whole = output.writeMapCloud((directory / "whole.pcd").string(), cloud);
    } catch (const pcl::IOException &) {
      // PCL 1.12 (Humble) refuses to compress an empty cloud, however its points are given.
      ASSERT_EQ(count, std::size_t{0});
      EXPECT_THROW(
        output.writeMapPoints((directory / "pieces.pcd").string(), count, read),
        pcl::IOException);
      continue;
    }
    ASSERT_EQ(output.writeMapPoints((directory / "pieces.pcd").string(), count, read), whole);
    const std::string a = bytes(directory / "whole.pcd");
    const std::string b = bytes(directory / "pieces.pcd");
    if (count < 2000000) {
      EXPECT_EQ(a, b);
      continue;
    }
    const std::size_t header = a.find("DATA binary_compressed\n") + 23;
    EXPECT_EQ(a.substr(0, header), b.substr(0, header));
    EXPECT_LT(b.size(), a.size() * 101 / 100);
    MapCloud loaded;
    ASSERT_EQ(pcl::io::loadPCDFile((directory / "pieces.pcd").string(), loaded), 0);
    ASSERT_EQ(loaded.size(), cloud.size());
    EXPECT_EQ(std::memcmp(loaded.points.data(), cloud.points.data(), count * 16), 0);
  }
  std::filesystem::remove_all(directory);
}

}  // namespace
}  // namespace ports
}  // namespace graphslam
