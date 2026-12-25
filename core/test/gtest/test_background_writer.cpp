// Copyright 2026 lidarslam_ros2 contributors.
// SPDX-License-Identifier: BSD-2-Clause
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <thread>
#include <vector>

#include "graph_based_slam/background_writer.hpp"

TEST(BackgroundWriter, PostReturnsWhileTheDiskWaits)
{
  std::vector<int> written;
  std::promise<void> disk;
  std::shared_future<void> ready = disk.get_future().share();
  graphslam::BackgroundWriter writer;
  writer.post([ready]() {ready.wait();}, 10U);
  for (int i = 0; i < 100; ++i) {
    writer.post([&written, i]() {written.push_back(i);}, 10U);
  }
  disk.set_value();
  writer.flush();
  ASSERT_EQ(written.size(), 100U);
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(written[i], i);
  }
}

TEST(BackgroundWriter, TheMemoryThatWaitsIsBounded)
{
  std::promise<void> disk;
  std::shared_future<void> ready = disk.get_future().share();
  graphslam::BackgroundWriter writer(100U);
  writer.post([ready]() {ready.wait();}, 60U);
  writer.post([]() {}, 60U);  // 120 bytes wait now
  std::atomic<bool> third{false};
  std::thread producer([&]() {
      writer.post([]() {}, 1U);
      third = true;
    });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_FALSE(third);
  disk.set_value();
  producer.join();
  EXPECT_TRUE(third);
}

TEST(BackgroundWriter, TheDestructorWritesWhatWaits)
{
  int written = 0;
  {
    graphslam::BackgroundWriter writer;
    for (int i = 0; i < 20; ++i) {
      writer.post([&written]() {++written;}, 1U);
    }
  }
  EXPECT_EQ(written, 20);
  graphslam::BackgroundWriter unused;
  unused.flush();
}
