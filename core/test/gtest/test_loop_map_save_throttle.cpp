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

#include <chrono>

#include "graph_based_slam/loop_map_save_throttle.hpp"

using graphslam::scheduling::LoopMapSaveThrottle;
using std::chrono::seconds;

namespace
{
const LoopMapSaveThrottle::Clock::time_point kStart {seconds(1000)};
}  // namespace

TEST(LoopMapSaveThrottle, NothingIsDueWithoutAChange)
{
  LoopMapSaveThrottle throttle;
  EXPECT_FALSE(throttle.due(kStart));
  throttle.saved(kStart, kStart + seconds(1));
  EXPECT_FALSE(throttle.due(kStart + seconds(3600)));
}

TEST(LoopMapSaveThrottle, TheFirstChangeIsDueAtOnce)
{
  LoopMapSaveThrottle throttle;
  throttle.changed();
  EXPECT_TRUE(throttle.due(kStart));
}

TEST(LoopMapSaveThrottle, WritesTakeATenthOfTheTime)
{
  LoopMapSaveThrottle throttle;
  throttle.changed();
  throttle.saved(kStart, kStart + seconds(10));
  EXPECT_FALSE(throttle.due(kStart + seconds(10)));
  throttle.changed();
  // 10 s of writing, then 90 s without: the change stays pending until then.
  EXPECT_FALSE(throttle.due(kStart + seconds(99)));
  EXPECT_TRUE(throttle.due(kStart + seconds(101)));
}
