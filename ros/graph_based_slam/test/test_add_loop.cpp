// Copyright 2026 Sasaki
// All rights reserved.
//
// Software License Agreement (BSD 2-Clause Simplified License)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//  * Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>  // NOLINT(build/include_order)
#include <gtest/gtest.h>  // NOLINT(build/include_order)
#include <pcl/point_cloud.h>  // NOLINT(build/include_order)
#include <pcl/point_types.h>  // NOLINT(build/include_order)
#include <pcl_conversions/pcl_conversions.h>  // NOLINT(build/include_order)

#include <lidarslam_msgs/msg/new_sub_map.hpp>
#include <lidarslam_msgs/srv/add_loop.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "graph_based_slam/graph_based_slam_component.h"

// add_loop and new_submap: a robot walks around a block and is back at its start, where the
// odometry is 0.6 m off. The loop search is given nothing to find; the loop comes from outside.

namespace
{
using lidarslam_msgs::msg::NewSubMap;
using AddLoop = lidarslam_msgs::srv::AddLoop;

constexpr int kSubmaps = 17;

struct Box
{
  Eigen::Vector3d low, high;
};

Box box(double x0, double y0, double x1, double y1)
{
  return {{x0, y0, 0.0}, {x1, y1, 3.0}};
}

// A hall with a block in the middle; recesses and pillars make every side different.
std::vector<Box> hall()
{
  return {box(-3, -3, 11, -2.8), box(-3, 10.8, 4, 11), box(4, 11.5, 11, 11.7),
    box(-3, -3, -2.8, 11), box(10.8, -3, 11, 5), box(11.6, 5, 11.8, 11), box(2, 2, 6, 6),
    box(-2.8, 1, -2.2, 2), box(3, -2.8, 3.5, -2), box(9.9, 2, 10.8, 2.4), box(7, 10, 7.4, 10.8)};
}

pcl::PointCloud<pcl::PointXYZI> scanOf(
  const std::vector<Box> & boxes,
  const Eigen::Isometry3d & pose)
{
  pcl::PointCloud<pcl::PointXYZI> cloud;
  const Eigen::Vector3d origin = pose.translation();
  for (int i = 0; i < 360; ++i) {
    for (int j = -10; j <= 25; ++j) {
      const double azimuth = i * M_PI / 180.0, elevation = j * 1.5 * M_PI / 180.0;
      const Eigen::Vector3d local(std::cos(elevation) * std::cos(azimuth),
        std::cos(elevation) * std::sin(azimuth), std::sin(elevation));
      const Eigen::Vector3d ray = pose.linear() * local;
      double range = ray.z() < -1e-9 ? -origin.z() / ray.z() : 1e9;
      for (const Box & b : boxes) {
        double near = -1e9, far = 1e9;
        for (int k = 0; k < 3; ++k) {
          const double d = std::abs(ray(k)) < 1e-12 ? 1e-12 : ray(k);
          const double one = (b.low(k) - origin(k)) / d, two = (b.high(k) - origin(k)) / d;
          near = std::max(near, std::min(one, two));
          far = std::min(far, std::max(one, two));
        }
        if (near <= far && near > 0.0) {
          range = std::min(range, near);
        }
      }
      if (range < 40.0) {
        pcl::PointXYZI p;
        p.getVector3fMap() = (local * range).cast<float>();
        p.intensity = 1.0F;
        cloud.push_back(p);
      }
    }
  }
  return cloud;
}

// 2 m a submap along a square of 8 m; the last one is at the start again.
Eigen::Isometry3d truth(int index)
{
  const int side = (index / 4) % 4;
  const double along = 2.0 * (index % 4);
  const Eigen::Vector2d corner[4] = {{0, 0}, {8, 0}, {8, 8}, {0, 8}};
  const double yaw = side * M_PI / 2;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() << corner[side].x() + along * std::cos(yaw),
    corner[side].y() + along * std::sin(yaw), 1.0;
  pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

Eigen::Isometry3d odometry(int index)
{
  return Eigen::Translation3d(0.6 * index / (kSubmaps - 1), 0.0, 0.0) * truth(index);
}

class AddLoopTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);  // as graph_based_slam_node
    options.parameter_overrides(
      {{"use_odom_input", true}, {"odom_cloud_sync_use_exact_time", true},
        {"cloud_subscriber_qos_reliable", true}, {"submap_distance_threshold", 1.5},
        {"threshold_loop_closure_score", 0.0}, {"distance_loop_closure", 1000.0},
        {"use_save_map_in_loop", false}});
    backend_ = std::make_shared<graphslam::GraphBasedSlamComponent>(options);
    node_ = std::make_shared<rclcpp::Node>("test_add_loop");
    executor_.add_node(backend_);
    executor_.add_node(node_);
    const auto qos = rclcpp::QoS(rclcpp::KeepAll()).reliable();
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom_input", qos);
    cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_input", qos);
    path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
      "modified_path", qos, [this](nav_msgs::msg::Path::SharedPtr msg) {path_ = msg;});
    client_ = node_->create_client<AddLoop>("add_loop");
    ASSERT_TRUE(
      spinUntil(
        [this]() {
          return odom_pub_->get_subscription_count() > 0 &&
                 cloud_pub_->get_subscription_count() > 0 && client_->service_is_ready();
        }));
  }

  void TearDown() override
  {
    executor_.remove_node(backend_);
    backend_.reset();
  }

  bool spinUntil(const std::function<bool()> & done, double seconds = 60.0)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (!done()) {
      if (std::chrono::steady_clock::now() > end) {
        return false;
      }
      executor_.spin_once(std::chrono::milliseconds(50));
    }
    return true;
  }

  void drive(int first, int last)
  {
    const auto world = hall();
    for (int i = first; i <= last; ++i) {
      const Eigen::Isometry3d pose = odometry(i);
      const Eigen::Quaterniond q(pose.rotation());
      nav_msgs::msg::Odometry odom;
      odom.header.stamp.sec = 100 + i;
      odom.header.frame_id = "odom";
      odom.child_frame_id = "base_link";
      odom.pose.pose.position.x = pose.translation().x();
      odom.pose.pose.position.y = pose.translation().y();
      odom.pose.pose.position.z = pose.translation().z();
      odom.pose.pose.orientation.x = q.x();
      odom.pose.pose.orientation.y = q.y();
      odom.pose.pose.orientation.z = q.z();
      odom.pose.pose.orientation.w = q.w();
      sensor_msgs::msg::PointCloud2 cloud;
      pcl::toROSMsg(scanOf(world, truth(i)), cloud);
      cloud.header.stamp = odom.header.stamp;
      cloud.header.frame_id = "base_link";
      odom_pub_->publish(odom);
      cloud_pub_->publish(cloud);
      executor_.spin_some();
    }
  }

  AddLoop::Response::SharedPtr call(int from, int to, double x, double radius)
  {
    auto request = std::make_shared<AddLoop::Request>();
    request->from_index = from;
    request->to_index = to;
    request->pose.position.x = x;
    request->search_radius_m = radius;
    auto future = client_->async_send_request(request);
    const bool answered = spinUntil(
      [&future]() {return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;});
    return answered ? future.get() : nullptr;
  }

  // First: the executor and the nodes need it.
  struct Ros
  {
    Ros() {rclcpp::init(0, nullptr);}
    ~Ros() {rclcpp::shutdown();}
  } ros_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<graphslam::GraphBasedSlamComponent> backend_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Client<AddLoop>::SharedPtr client_;
  nav_msgs::msg::Path::SharedPtr path_;
};

TEST_F(AddLoopTest, ALoopFromOutsideIsCheckedAndBendsTheGraph)
{
  const auto early = call(0, 1, 0.0, 2.0);
  ASSERT_TRUE(early);
  EXPECT_FALSE(early->accepted);

  // The subscriber comes when most submaps are there: it gets them all the same, in order.
  drive(0, 11);
  std::vector<NewSubMap::SharedPtr> offered;
  const auto submap_sub = node_->create_subscription<NewSubMap>(
    "new_submap", rclcpp::QoS(rclcpp::KeepAll()).reliable(),
    [&offered](NewSubMap::SharedPtr msg) {offered.push_back(msg);});
  ASSERT_TRUE(spinUntil([&]() {return submap_sub->get_publisher_count() > 0;}));
  drive(12, kSubmaps - 1);
  ASSERT_TRUE(spinUntil([&offered]() {return offered.size() >= kSubmaps;}));
  ASSERT_EQ(offered.size(), static_cast<std::size_t>(kSubmaps));
  for (int i = 0; i < kSubmaps; ++i) {
    EXPECT_EQ(offered[i]->index, i);
    EXPECT_GT(offered[i]->submap.cloud.width, 1000U);
    EXPECT_NEAR(offered[i]->submap.pose.position.x, odometry(i).translation().x(), 1e-9);
    EXPECT_TRUE(offered[i]->loop_from.empty());
  }

  const auto refused = call(3, 3, 0.0, 2.0);
  ASSERT_TRUE(refused);
  EXPECT_FALSE(refused->accepted);
  EXPECT_NE(refused->message.find("two different submaps"), std::string::npos);
  // The far side of the block is not the start.
  const auto wrong = call(0, 8, 0.0, 1.0);
  ASSERT_TRUE(wrong);
  EXPECT_FALSE(wrong->accepted) << wrong->message;
  EXPECT_FALSE(path_);

  // The last submap is where the first one was; the guess is 0.4 m off, and backwards.
  const auto found = call(kSubmaps - 1, 0, 0.4, 1.5);
  ASSERT_TRUE(found);
  ASSERT_TRUE(found->accepted) << found->message;
  EXPECT_NEAR(found->pose.position.x, 0.0, 0.05);
  EXPECT_NEAR(found->pose.position.y, 0.0, 0.05);
  ASSERT_TRUE(spinUntil([this]() {return path_ != nullptr;}));
  ASSERT_EQ(path_->poses.size(), static_cast<std::size_t>(kSubmaps));
  // The odometry has it 0.6 m away.
  EXPECT_LT(std::abs(path_->poses.back().pose.position.x - path_->poses[0].pose.position.x), 0.2);

  // The next submap tells of the loop.
  drive(kSubmaps, kSubmaps);
  ASSERT_TRUE(spinUntil([&offered]() {return offered.size() > kSubmaps;}));
  ASSERT_EQ(offered.back()->loop_from.size(), 1U);
  EXPECT_EQ(offered.back()->loop_from[0], 0);
  EXPECT_EQ(offered.back()->loop_to[0], kSubmaps - 1);
}
}  // namespace
