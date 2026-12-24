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

// Map points in a temporary file, for maps that should not be held in memory while they are saved.

#ifndef GRAPH_BASED_SLAM__POINT_SPOOL_HPP_
#define GRAPH_BASED_SLAM__POINT_SPOOL_HPP_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "graph_based_slam/map_point.hpp"

namespace graphslam
{
namespace map_saver
{

// A temporary file of points, 16 bytes each (x, y, z, intensity), without a name where the system
// allows it (so nothing stays behind after a crash).
class PointFile
{
public:
  using Record = std::array<float, 4>;

  // Null when the file cannot be created in the directory.
  static std::unique_ptr<PointFile> create(const std::string & directory)
  {
    if (directory.empty()) {
      return nullptr;
    }
    std::random_device random;
    for (int attempt = 0; attempt < 8; ++attempt) {
      const std::string path = directory + "/.map_points." + std::to_string(random()) + ".tmp";
      if (std::FILE * file = std::fopen(path.c_str(), "wb+x")) {
        return std::unique_ptr<PointFile>(new PointFile(file, path));
      }
    }
    return nullptr;
  }
  ~PointFile()
  {
    std::fclose(file_);
    if (!removed_) {
      std::remove(path_.c_str());
    }
  }
  PointFile(const PointFile &) = delete;
  PointFile & operator=(const PointFile &) = delete;

  bool write(std::size_t first, const Record * points, std::size_t count)
  {
    return seek(first) && std::fwrite(points, sizeof(Record), count, file_) == count;
  }
  bool read(std::size_t first, Record * points, std::size_t count)
  {
    return seek(first) && std::fread(points, sizeof(Record), count, file_) == count;
  }

private:
  PointFile(std::FILE * file, std::string path)
  : file_(file), path_(std::move(path))
  {
    // The callers move whole blocks; an error then also shows at the call it belongs to.
    std::setvbuf(file_, nullptr, _IONBF, 0);
    removed_ = std::remove(path_.c_str()) == 0;
  }
  bool seek(std::size_t point)
  {
#ifdef _WIN32
    return _fseeki64(file_, static_cast<std::int64_t>(point * sizeof(Record)), SEEK_SET) == 0;
#else
    return fseeko(file_, static_cast<off_t>(point * sizeof(Record)), SEEK_SET) == 0;
#endif
  }

  std::FILE * file_;
  std::string path_;
  bool removed_ {false};
};

inline PointFile::Record toRecord(const MapPoint & p)
{
  return {{p.x, p.y, p.z, p.intensity}};
}

inline MapPoint toMapPoint(const PointFile::Record & r)
{
  MapPoint p;
  p.x = r[0];
  p.y = r[1];
  p.z = r[2];
  p.intensity = r[3];
  return p;
}

// Points appended one by one and read back in blocks: in a temporary file in `directory`, or in
// memory when that is empty or cannot be written (a full disk).
class PointSpool
{
public:
  explicit PointSpool(const std::string & directory)
  : file_(PointFile::create(directory)) {}

  void push(const MapPoint & point)
  {
    tail_.push_back(toRecord(point));
    ++size_;
    if (file_ && tail_.size() >= kBlock) {
      flush();
    }
  }
  std::size_t size() const {return size_;}

  void read(std::size_t first, std::size_t count, PointFile::Record * out)
  {
    if (first < written_) {
      const std::size_t n = std::min(count, written_ - first);
      if (!file_->read(first, out, n)) {
        throw std::runtime_error("cannot read the temporary file of the map");
      }
      first += n;
      count -= n;
      out += n;
    }
    std::copy_n(tail_.begin() + static_cast<std::ptrdiff_t>(first - written_), count, out);
  }

private:
  static constexpr std::size_t kBlock = 65536U;

  void flush()
  {
    if (file_->write(written_, tail_.data(), tail_.size())) {
      written_ += tail_.size();
      tail_.clear();
      return;
    }
    std::vector<PointFile::Record> all(size_);
    read(0, size_, all.data());
    tail_ = std::move(all);
    written_ = 0U;
    file_.reset();
  }

  std::unique_ptr<PointFile> file_;
  // The points before written_ are in the file, the others here.
  std::vector<PointFile::Record> tail_;
  std::size_t written_ {0U};
  std::size_t size_ {0U};
};

}  // namespace map_saver
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__POINT_SPOOL_HPP_
