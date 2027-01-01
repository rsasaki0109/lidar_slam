// Copyright 2026 lidarslam_ros2 contributors. BSD-2-Clause.
//
// RKO-LIO without an IMU. RKO-LIO reads the IMU for the motion it starts a scan's registration from
// and deskews the scan with. Here both come from the scans: a continuous-time registration against a
// coarse map and then RKO-LIO's local map finds the pose at the end of the scan and the twist during
// it, each point placed at its own time (as in CT-ICP and GLIM's odometry_estimation_ct). RKO-LIO
// gets the deskewed scan and IMU samples that make it predict that pose; it keeps the local map,
// the trajectory, the checks on a scan and the covariance.
// Gravity is not observed: the first scan's attitude is taken as level.
//
// The same registration can also use an IMU (`plane_odometry`), for scans RKO-LIO's point-to-point
// registration does poorly on, such as those of a depth camera with its narrow view. The gyroscope
// then predicts the turn between two scans, and the accelerometer gives the first scan's attitude.

#ifndef LIDARSLAM_CORE__LIDAR_ONLY_ODOMETRY_HPP_
#define LIDARSLAM_CORE__LIDAR_ONLY_ODOMETRY_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "rko_lio/core/voxel_hash_map.hpp"
#include "rko_lio/driver/offline_driver.hpp"

namespace lidarslam_core
{

// One scan for estimate_scan_motion: points in the base frame, and their times as a fraction of the
// interval that starts at the end of the previous scan (0) and ends at the end of this one (1).
struct TimedPoints
{
  std::vector<Eigen::Vector3d> points;
  std::vector<double> fractions;
};

// VoxelHashMap::local_normal(point) with its default arguments, the same to the last bit, without
// listing all the points around: only the nearest are kept, and a voxel that is farther than those
// is left out.
std::optional<Eigen::Vector3d> surface_normal(
  const rko_lio::core::VoxelHashMap & map, const Eigen::Vector3d & point);

struct ScanMotionOptions
{
  int max_iterations = 20;
  double start_distance = 2.0;  // correspondence distance of the first iteration [m] ...
  double end_distance = 0.5;    // ... and of the last ones
  // Of the robust weight [m]; a third of the correspondence distance while that is more: a
  // prediction that is off by a few degrees leaves residuals of a metre.
  double residual_scale = 0.1;
  std::size_t min_correspondences = 50;
  // Standard deviations of the twist's difference from the predicted one, over the interval ...
  double twist_translation_sigma = 0.1;  // [m]
  double twist_rotation_sigma = 0.2;     // [rad]
  // ... and of the gap between the previous scan's end and where this twist starts. Not zero: a scan
  // measures the pose at its middle, and with the start held at a pose that is wrong by e the end
  // comes out wrong by -e, the next one by e again, and so on.
  double gap_translation_sigma = 0.05;  // [m]
  double gap_rotation_sigma = 0.02;     // [rad]
};

struct ScanMotion
{
  using Tangent = Eigen::Matrix<double, 6, 1>;

  bool valid = false;
  Sophus::SE3d end;                   // pose at fraction 1
  Tangent twist = Tangent::Zero();  // log of the motion over the interval, body frame
  std::size_t correspondences = 0;
  // Mean of J^T J over the correspondences, J = [n, (p - end) x n] on world axes: which directions
  // the scan measures.
  Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
  double agreement = 0.0;  // mean robust weight over all the points: 1 = every one on a plane
};

// The motion of one scan that follows a scan ending at `previous`: point-to-plane registration of its
// points against `map`, each placed at end * exp((fraction - 1) * twist). The search starts from the
// twist `predicted`, or from `initial`; the prior stays at `predicted`.
ScanMotion estimate_scan_motion(
  const rko_lio::core::VoxelHashMap & map, const Sophus::SE3d & previous, const TimedPoints & scan,
  const ScanMotion::Tangent & predicted, const ScanMotionOptions & options,
  const ScanMotion * initial = nullptr);

// Turns off what needs a real IMU (gravity, biases, standstill, gait, ...) and returns the names of
// the parameters that were on.
std::vector<std::string> use_without_imu(rko_lio::driver::DriverConfig & config);

class LidarOnlyDriver
{
public:
  using Log = std::function<void(const std::string &)>;

  // The configuration is passed through use_without_imu, but for its IMU extrinsic and unit when
  // `use_imu` is set.
  LidarOnlyDriver(
    rko_lio::driver::DriverConfig config, rko_lio::driver::OfflineDriver::OutputCallback on_output,
    Log info, Log warn, bool use_imu = false);

  // Registers the scan before it returns; with an IMU, once a newer IMU sample is there. Scans from
  // before the first IMU sample are left out.
  void add_lidar(const rko_lio::driver::PointCloudView & cloud, rko_lio::core::Nsec header_stamp);

  // A sample in the IMU's frame, in time order. Only with `use_imu`.
  void add_imu(
    rko_lio::core::Nsec time, const Eigen::Vector3d & acceleration,
    const Eigen::Vector3d & angular_velocity);

  // Scans that still wait for a newer IMU sample.
  std::size_t waiting_scans() const {return scans_.size();}

  rko_lio::driver::OfflineDriver & driver() {return driver_;}
  const rko_lio::driver::OfflineDriver & driver() const {return driver_;}
  // Scans whose motion could not be estimated: the predicted motion was used.
  std::size_t predicted_scans() const {return predicted_scans_;}

private:
  using Tangent = ScanMotion::Tangent;

  struct Scan
  {
    rko_lio::driver::PointCloudView cloud;  // of `data`
    std::vector<std::uint8_t> data;
    rko_lio::core::Timestamps times;
    rko_lio::core::Vector3dVector points;
  };

  // The scan's data, copied, and its points with their times; nothing when it cannot be used.
  std::optional<Scan> read_scan(
    const rko_lio::driver::PointCloudView & cloud, rko_lio::core::Nsec header_stamp) const;
  void register_scan(Scan & scan);
  void register_first_scan(Scan & scan);
  void register_waiting_scans();
  // The turn from `begin` to `end` by the gyroscope, in the base frame; nothing when samples miss.
  std::optional<Sophus::SO3d> gyro_turn(rko_lio::core::Nsec begin, rko_lio::core::Nsec end) const;
  // The specific force around `time` in the base frame there: upwards, but for the acceleration.
  Eigen::Vector3d upwards(rko_lio::core::Nsec time) const;

  rko_lio::driver::OdometryOutput with_covariance(rko_lio::driver::OdometryOutput output) const;
  // The points within range, moved to the base frame.
  TimedPoints timed_points(
    const rko_lio::core::Vector3dVector & scan, const rko_lio::core::Timestamps & times,
    rko_lio::core::Nsec start) const;
  ScanMotion scan_motion(
    const TimedPoints & scan, double interval, const std::optional<Sophus::SO3d> & turn);
  // Hands RKO-LIO the cloud with every point where the LiDAR would have seen it at `end`.
  void add_deskewed(
    const rko_lio::driver::PointCloudView & cloud, const rko_lio::core::Vector3dVector & points,
    rko_lio::core::Nsec end);
  // The IMU samples up to just after `end` that make RKO-LIO predict `pose` there.
  void feed_motion(const Sophus::SE3d & pose, rko_lio::core::Nsec end);

  bool use_imu_;
  Sophus::SO3d imu2base_;
  std::string acceleration_unit_;
  rko_lio::driver::DriverConfig config_;  // as given; the driver's own does no deskewing
  rko_lio::driver::OfflineDriver driver_;
  Log warn_;
  rko_lio::core::VoxelHashMap coarse_map_;
  ScanMotion motion_;  // of the scan being registered
  Tangent velocity_ = Tangent::Zero();  // body twist during the last registered scan [m/s, rad/s]
  // The sample after the last scan's end, which RKO-LIO reads with the next scan.
  rko_lio::core::ImuControl waiting_sample_;
  std::vector<std::uint8_t> deskewed_data_;
  std::deque<rko_lio::core::ImuControl> imu_;  // on base axes, from the last registered scan on
  std::deque<Scan> scans_;                     // waiting for a newer IMU sample
  Eigen::Vector3d gyro_bias_ = Eigen::Vector3d::Zero();
  double acceleration_scale_ = 0.0;
  std::size_t predicted_scans_ = 0;
  double usual_agreement_ = 0.0;  // of the scans so far, the later ones counting more
};

}  // namespace lidarslam_core

#endif  // LIDARSLAM_CORE__LIDAR_ONLY_ODOMETRY_HPP_
