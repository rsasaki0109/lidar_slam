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

#ifndef GRAPH_BASED_SLAM__LOOP_MAP_SAVE_THROTTLE_HPP_
#define GRAPH_BASED_SLAM__LOOP_MAP_SAVE_THROTTLE_HPP_

#include <chrono>
#include <mutex>

namespace graphslam
{
namespace scheduling
{

// When to write the map after loops (use_save_map_in_loop). A write takes longer the larger the
// map is, and no loop is searched while it runs, so writes get at most kMaxShare of the time:
// after one that took T, the next starts T * (1 / kMaxShare - 1) after its end at the earliest.
// The loops until then share that write. Thread-safe.
class LoopMapSaveThrottle
{
public:
  using Clock = std::chrono::steady_clock;
  static constexpr double kMaxShare = 0.1;

  // The graph changed: the map on disk is out of date.
  void changed()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_ = true;
  }

  bool due(Clock::time_point now) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return pending_ && now >= not_before_;
  }

  // The map was written, with every change so far.
  void saved(Clock::time_point start, Clock::time_point end)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_ = false;
    not_before_ = end + std::chrono::duration_cast<Clock::duration>(
      (end - start) * (1.0 / kMaxShare - 1.0));
  }

private:
  mutable std::mutex mutex_;
  bool pending_ {false};
  Clock::time_point not_before_ {Clock::time_point::min()};
};

}  // namespace scheduling
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__LOOP_MAP_SAVE_THROTTLE_HPP_
