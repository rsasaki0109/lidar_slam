// Copyright 2026 lidarslam_ros2 contributors.
// SPDX-License-Identifier: BSD-2-Clause
#ifndef GRAPH_BASED_SLAM__BACKGROUND_WRITER_HPP_
#define GRAPH_BASED_SLAM__BACKGROUND_WRITER_HPP_

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

namespace graphslam
{
// Does the disk writes of a running session one after another on a thread of its own, in the order
// given. A write can wait for the disk for hundreds of milliseconds; on the thread that processes
// the scans the pose would stand still for as long. Calls must not throw.
class BackgroundWriter
{
public:
  // With more than `limit_bytes` waiting, the next call waits too: a disk that is too slow for the
  // session must not fill the memory.
  explicit BackgroundWriter(std::size_t limit_bytes = 16U * 1024U * 1024U)
  : limit_bytes_(limit_bytes) {}

  // Does every call still waiting first.
  ~BackgroundWriter()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    changed_.notify_all();
    if (thread_.joinable()) {
      thread_.join();
    }
  }
  BackgroundWriter(const BackgroundWriter &) = delete;
  BackgroundWriter & operator=(const BackgroundWriter &) = delete;

  // `bytes`: the memory the call holds until it is done.
  void post(std::function<void()> call, std::size_t bytes)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait(lock, [this]() {return waiting_bytes_ <= limit_bytes_;});
    if (!thread_.joinable()) {
      thread_ = std::thread([this]() {run();});
    }
    calls_.push_back({std::move(call), bytes});
    waiting_bytes_ += bytes;
    ++posted_;
    changed_.notify_all();
  }

  // Waits until every call posted so far is done.
  void flush()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    const std::size_t target = posted_;
    changed_.wait(lock, [this, target]() {return done_ >= target;});
  }

private:
  struct Call
  {
    std::function<void()> run;
    std::size_t bytes;
  };

  void run()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    while (true) {
      changed_.wait(lock, [this]() {return stop_ || !calls_.empty();});
      if (calls_.empty()) {
        return;
      }
      const std::size_t bytes = calls_.front().bytes;
      {
        const Call call = std::move(calls_.front());
        calls_.pop_front();
        lock.unlock();
        call.run();
      }
      lock.lock();
      waiting_bytes_ -= bytes;
      ++done_;
      changed_.notify_all();
    }
  }

  const std::size_t limit_bytes_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::deque<Call> calls_;
  std::size_t waiting_bytes_ = 0U;
  std::size_t posted_ = 0U;
  std::size_t done_ = 0U;
  bool stop_ = false;
  std::thread thread_;
};
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__BACKGROUND_WRITER_HPP_
