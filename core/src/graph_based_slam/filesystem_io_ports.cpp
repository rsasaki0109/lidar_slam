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

#include "filesystem_io_ports.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <pcl/io/lzf.h>  // NOLINT(build/include_order)
#include <pcl/io/pcd_io.h>  // NOLINT(build/include_order)

#include "graph_based_slam/map_saver.hpp"

namespace graphslam
{
namespace adapters
{
namespace
{
void createParentDirectory(const std::string & path)
{
  const std::filesystem::path parent = std::filesystem::path(path).parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent);
  }
}
}  // namespace

PcdSubmapStorage::PcdSubmapStorage(std::string directory)
: directory_(std::move(directory))
{
  std::filesystem::create_directories(directory_);
}

bool PcdSubmapStorage::store(int index, const ports::PointCloud & cloud)
{
  if (index < 0) {return false;}
  std::lock_guard<std::mutex> lock(mutex_);
  const bool stored = pcl::io::savePCDFileBinaryCompressed(
    map_saver::submapCachePath(directory_, index), cloud) == 0;
  point_counts_[index] = stored ? cloud.size() : 0;
  return stored;
}

std::vector<bool> PcdSubmapStorage::storeBatch(
  const std::vector<ports::SubmapWrite> & writes)
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<bool> results;
  results.reserve(writes.size());
  for (const auto & write : writes) {
    const bool stored = write.index >= 0 && write.cloud &&
      pcl::io::savePCDFileBinaryCompressed(
      map_saver::submapCachePath(directory_, write.index), *write.cloud) == 0;
    if (write.index >= 0) {
      point_counts_[write.index] = stored ? write.cloud->size() : 0;
    }
    results.push_back(stored);
  }
  return results;
}

ports::PointCloudPtr PcdSubmapStorage::load(int index) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  ports::PointCloudPtr cloud(new ports::PointCloud);
  // Only what this instance stored: after a failed write, the file at the index may be cut short
  // or left by an earlier run, and the caller still has the cloud.
  const auto stored = point_counts_.find(index);
  if (stored == point_counts_.end() || stored->second == 0 ||
    pcl::io::loadPCDFile(map_saver::submapCachePath(directory_, index), *cloud) == -1)
  {
    cloud->clear();
  }
  return cloud;
}

std::size_t PcdSubmapStorage::pointCount(int index) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = point_counts_.find(index);
  return found == point_counts_.end() ? 0 : found->second;
}

bool FilesystemMapOutput::prepareDirectory(const std::string & directory)
{
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  return !error;
}

bool FilesystemMapOutput::removeByExtension(
  const std::string & directory, const std::vector<std::string> & extensions)
{
  if (!std::filesystem::exists(directory)) {return true;}
  std::error_code error;
  for (const auto & entry : std::filesystem::directory_iterator(directory)) {
    const std::string extension = entry.path().extension().string();
    if (std::find(extensions.begin(), extensions.end(), extension) != extensions.end()) {
      std::filesystem::remove(entry.path(), error);
      if (error) {return false;}
    }
  }
  return true;
}

bool FilesystemMapOutput::writeBytes(
  const std::string & artifact, const std::string & bytes)
{
  createParentDirectory(artifact);
  std::ofstream output(artifact, std::ios::binary);
  if (!output.is_open()) {return false;}
  output.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  return output.good();
}

bool FilesystemMapOutput::appendBytes(
  const std::string & artifact, const std::string & bytes)
{
  createParentDirectory(artifact);
  std::ofstream output(artifact, std::ios::binary | std::ios::app);
  if (!output.is_open()) {return false;}
  output.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  return output.good();
}

bool FilesystemMapOutput::writePointCloud(
  const std::string & artifact, const ports::PointCloud & cloud)
{
  createParentDirectory(artifact);
  return pcl::io::savePCDFileBinaryCompressed(artifact, cloud) == 0;
}

bool FilesystemMapOutput::writePointCloudXyz(
  const std::string & artifact, const ports::PointCloudXyz & cloud)
{
  createParentDirectory(artifact);
  return pcl::io::savePCDFileBinary(artifact, cloud) == 0;
}

bool FilesystemMapOutput::writeMapCloud(
  const std::string & artifact, const ports::MapCloud & cloud)
{
  createParentDirectory(artifact);
  return pcl::io::savePCDFileBinaryCompressed(artifact, cloud) == 0;
}

bool FilesystemMapOutput::writeMapPoints(
  const std::string & artifact, std::size_t count, const MapPointReader & read)
{
  constexpr std::size_t kWhole = 32U << 20U;
  const std::size_t bytes = count * sizeof(ports::MapCloud::PointType);
  if (bytes <= kWhole) {
    return MapOutputPort::writeMapPoints(artifact, count, read);
  }
  // The format keeps both sizes in 32 bits.
  if (bytes > std::numeric_limits<std::uint32_t>::max()) {
    return false;
  }
  createParentDirectory(artifact);
  std::ofstream out(artifact, std::ios::binary | std::ios::trunc);
  // What pcl::PCDWriter::writeBinaryCompressed writes, but for how the data is compressed: all x,
  // all y, all z, all intensities as one LZF stream. LZF streams put one after the other are one.
  out << pcl::PCDWriter::generateHeader(ports::MapCloud(), static_cast<int>(count)) <<
    "DATA binary_compressed\n";
  const std::streampos sizes = out.tellp();
  const auto put = [&out](std::uint32_t value) {
      out.write(reinterpret_cast<const char *>(&value), sizeof(value));
    };
  put(0U);
  put(static_cast<std::uint32_t>(bytes));
  constexpr std::size_t kPiece = 2U << 20U;  // floats
  std::vector<float> piece;
  piece.reserve(kPiece);
  std::vector<char> compressed(kPiece * sizeof(float) * 3U / 2U);
  std::vector<std::array<float, 4>> block(65536U);
  std::size_t written = 0U;
  for (std::size_t field = 0U; field < 4U; ++field) {
    for (std::size_t first = 0U; first < count; first += block.size()) {
      const std::size_t n = std::min(block.size(), count - first);
      read(first, n, block.data());
      for (std::size_t i = 0U; i < n; ++i) {
        piece.push_back(block[i][field]);
      }
      const bool last = first + n == count;
      if (piece.size() + block.size() > kPiece || last) {
        const unsigned int size = pcl::lzfCompress(
          piece.data(), static_cast<unsigned int>(piece.size() * sizeof(float)),
          compressed.data(), static_cast<unsigned int>(compressed.size()));
        if (size == 0U) {
          return false;
        }
        out.write(compressed.data(), size);
        written += size;
        piece.clear();
      }
    }
  }
  if (written > std::numeric_limits<std::uint32_t>::max()) {
    return false;
  }
  out.seekp(sizes);
  put(static_cast<std::uint32_t>(written));
  out.close();
  return !out.fail();
}

}  // namespace adapters
}  // namespace graphslam
