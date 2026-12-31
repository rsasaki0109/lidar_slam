// Copyright 2026 lidarslam_ros2 contributors. BSD-2-Clause.

#include "lidarslam_core/lidar_only_odometry.hpp"

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>
#include <string>
#include <tuple>
#include <utility>

#include "rko_lio/core/imu_acceleration_unit.hpp"
#include "rko_lio/core/preprocess_scan.hpp"
#include "rko_lio/core/util.hpp"
#include "rko_lio/core/voxel_down_sample.hpp"

namespace lidarslam_core
{

namespace
{
using rko_lio::core::Nsec;
using rko_lio::core::to_seconds;
using Tangent = Eigen::Matrix<double, 6, 1>;
using Vector12 = Eigen::Matrix<double, 12, 1>;
using Matrix12 = Eigen::Matrix<double, 12, 12>;

constexpr double kCoarseVoxel = 1.0;           // [m]
constexpr unsigned int kCoarsePoints = 20;     // per voxel
constexpr double kCoarseMapSpacing = 0.5;      // of the points a scan adds [m]
constexpr double kKeypointVoxel = 1.5;         // halved until there are enough keypoints [m]
constexpr std::size_t kEnoughKeypoints = 1200;
constexpr std::size_t kEnoughFineKeypoints = 1000;
constexpr double kMinKeypointVoxel = 0.1;      // [m]
constexpr double kUsualShare = 0.9;            // of the usual agreement: below it, other headings
constexpr double kStartDistance = 3.0;         // before a first motion is known [m]
constexpr int kSamplesPerScan = 10;
constexpr Nsec kAfterScan{1};
constexpr Nsec kStartStep{250'000};
// A scan's residuals are correlated; this many of them count as one independent measurement.
constexpr double kResidualsPerMeasurement = 10.0;
constexpr double kResidualSigma = 0.03;        // of one such measurement [m]
constexpr double kAccelerationSigma = 8.0;     // from one scan to the next [m/s^2]
constexpr double kAngularAccelerationSigma = 20.0;  // [rad/s^2]
// With an IMU:
constexpr double kGyroRateSigma = 0.02;        // of the predicted turn [rad/s]
constexpr double kGyroGapSigma = 0.005;        // ScanMotionOptions::gap_rotation_sigma [rad]
constexpr double kGyroBiasTime = 10.0;         // the bias follows the scans' turns over this [s]
constexpr double kMaxGyroBias = 0.05;          // [rad/s]
constexpr Nsec kLevelWindow{300'000'000};      // before and after the first scan, for its attitude
constexpr Nsec kMaxImuGap{100'000'000};        // longer ones: the turn is not predicted
constexpr std::size_t kMaxWaitingScans = 20;

// The point nearest to each voxel's centre, in the order the voxels are first seen.
TimedPoints thin(const TimedPoints & scan, const double voxel)
{
  struct Kept
  {
    std::size_t index;
    double distance;
  };
  tsl::robin_map<Eigen::Vector3i, std::size_t, rko_lio::core::VoxelHash> slots;
  std::vector<Kept> kept;
  slots.reserve(scan.points.size() / 8 + 16);
  for (std::size_t i = 0; i < scan.points.size(); ++i) {
    const Eigen::Vector3i key = rko_lio::core::point_to_voxel(scan.points[i], 1.0 / voxel);
    const Eigen::Vector3d centre = (key.cast<double>().array() + 0.5) * voxel;
    const double distance = (scan.points[i] - centre).squaredNorm();
    const auto [slot, inserted] = slots.try_emplace(key, kept.size());
    if (inserted) {
      kept.push_back({i, distance});
    } else if (distance < kept[slot.value()].distance) {
      kept[slot.value()] = {i, distance};
    }
  }
  TimedPoints result;
  result.points.reserve(kept.size());
  result.fractions.reserve(kept.size());
  for (const auto & k : kept) {
    result.points.push_back(scan.points[k.index]);
    result.fractions.push_back(scan.fractions[k.index]);
  }
  return result;
}

}  // namespace

std::optional<Eigen::Vector3d> surface_normal(
  const rko_lio::core::VoxelHashMap & map, const Eigen::Vector3d & point)
{
  constexpr std::size_t kNearest = 10;
  constexpr double kMinPlanarity = 0.5;
  struct Near
  {
    double distance2;
    std::size_t order;  // breaks ties: the voxel's place in local_normal's list, the point's in it
    Eigen::Vector3d point;
  };
  std::array<Near, kNearest> nearest;
  std::size_t count = 0;
  const double size = map.voxel_size_;
  const Eigen::Vector3i voxel = rko_lio::core::point_to_voxel(point, map.inv_voxel_size_);
  const auto visit = [&](const Eigen::Vector3d & p, const std::size_t order) {
      const double distance2 = (p - point).squaredNorm();
      if (count == kNearest && (distance2 > nearest[count - 1].distance2 ||
        (distance2 == nearest[count - 1].distance2 && order > nearest[count - 1].order)))
      {
        return;
      }
      std::size_t place = count < kNearest ? count++ : count - 1;
      for (; place > 0; --place) {
        const Near & before = nearest[place - 1];
        if (before.distance2 < distance2 ||
          (before.distance2 == distance2 && before.order < order))
        {
          break;
        }
        nearest[place] = before;
      }
      nearest[place] = {distance2, order, p};
    };
  const auto visit_voxel = [&](const int dx, const int dy, const int dz) {
      const Eigen::Vector3i around = voxel + Eigen::Vector3i(dx, dy, dz);
      const Eigen::Vector3d corner = around.cast<double>() * size;
      if (count == kNearest) {
        const Eigen::Vector3d outside =
          (corner - point).cwiseMax(point - corner - Eigen::Vector3d::Constant(size)).cwiseMax(0.0);
        // A point can lie outside its voxel by rounding.
        if (outside.squaredNorm() > nearest[count - 1].distance2 + 1e-6) {return;}
      }
      std::size_t order = static_cast<std::size_t>((dx + 1) * 9 + (dy + 1) * 3 + dz + 1) << 32;
      if (map.compact_points_) {
        const auto found = map.compact_map_.find(around);
        if (found == map.compact_map_.end()) {return;}
        for (const Eigen::Vector3f & offset : found.value()) {
          visit(corner + offset.cast<double>(), order++);
        }
      } else {
        const auto found = map.map_.find(around);
        if (found == map.map_.end()) {return;}
        for (const Eigen::Vector3d & p : found.value()) {visit(p, order++);}
      }
    };
  visit_voxel(0, 0, 0);
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        if (dx != 0 || dy != 0 || dz != 0) {visit_voxel(dx, dy, dz);}
      }
    }
  }
  if (count < kNearest) {return std::nullopt;}
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const Near & near : nearest) {mean += near.point;}
  mean /= static_cast<double>(kNearest);
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const Near & near : nearest) {
    const Eigen::Vector3d d = near.point - mean;
    covariance += d * d.transpose();
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  const Eigen::Vector3d & values = solver.eigenvalues();  // ascending
  if (!(values(2) > 0.0) || values(1) - values(0) < kMinPlanarity * values(2)) {
    return std::nullopt;
  }
  return Eigen::Vector3d(solver.eigenvectors().col(0));
}

ScanMotion estimate_scan_motion(
  const rko_lio::core::VoxelHashMap & map, const Sophus::SE3d & previous, const TimedPoints & scan,
  const Tangent & predicted, const ScanMotionOptions & options, const ScanMotion * initial)
{
  struct Match
  {
    bool used = false;
    // The search goes back and forth between a few neighbours: the last two with their normals.
    std::array<Eigen::Vector3d, 2> neighbors{
      Eigen::Vector3d::Constant(std::numeric_limits<double>::max()),
      Eigen::Vector3d::Constant(std::numeric_limits<double>::max())};
    std::array<std::optional<Eigen::Vector3d>, 2> normals;
    rko_lio::core::VoxelHashMap::NeighborhoodCache around;
    Vector12 jacobian = Vector12::Zero();  // end pose, twist
    double residual = 0.0;
    double weight = 0.0;
  };
  ScanMotion result;
  const auto fail = [&]() {
      result.valid = false;
      result.twist = predicted;
      result.end = previous * Sophus::SE3d::exp(predicted);
      return result;
    };
  fail();
  if (initial) {
    result.end = initial->end;
    result.twist = initial->twist;
  }
  std::vector<Match> matches(scan.points.size());
  const auto information = [](const double translation_sigma, const double rotation_sigma) {
      Tangent value;
      value.head<3>().setConstant(1.0 / (translation_sigma * translation_sigma));
      value.tail<3>().setConstant(1.0 / (rotation_sigma * rotation_sigma));
      return Tangent(value * kResidualSigma * kResidualSigma * kResidualsPerMeasurement);
    };
  const Tangent twist_prior =
    information(options.twist_translation_sigma, options.twist_rotation_sigma);
  const Tangent gap_prior = information(options.gap_translation_sigma, options.gap_rotation_sigma);
  double reach = options.start_distance;
  for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
    const double scale = std::max(options.residual_scale, reach / 3.0);
    const double scale2 = scale * scale;
    // Each match is computed on its own and summed in order below, so the result does not depend
    // on the threads.
    tbb::parallel_for(
      tbb::blocked_range<std::size_t>(0, scan.points.size(), 64), [&](const auto & range) {
        for (std::size_t i = range.begin(); i != range.end(); ++i) {
          Match & match = matches[i];
          match.used = false;
          const double s = scan.fractions[i] - 1.0;
          const Sophus::SE3d from_end = Sophus::SE3d::exp(s * result.twist);
          const Eigen::Vector3d at_end = from_end * scan.points[i];
          const Eigen::Vector3d point = result.end * at_end;
          const auto [neighbor, distance] = map.get_closest_neighbor(point, match.around);
          if (!(distance < reach)) {continue;}
          if (neighbor != match.neighbors[0]) {
            std::swap(match.neighbors[0], match.neighbors[1]);
            std::swap(match.normals[0], match.normals[1]);
            if (neighbor != match.neighbors[0]) {
              match.neighbors[0] = neighbor;
              match.normals[0] = surface_normal(map, neighbor);
            }
          }
          const std::optional<Eigen::Vector3d> & normal = match.normals[0];
          if (!normal) {continue;}
          match.residual = normal->dot(point - neighbor);
          const double w = scale2 / (scale2 + match.residual * match.residual);
          match.weight = w * w;
          const Eigen::Vector3d normal_end = result.end.so3().inverse() * *normal;
          const Eigen::Vector3d normal_own = from_end.so3().inverse() * normal_end;
          match.jacobian.segment<3>(0) = normal_end;
          match.jacobian.segment<3>(3) = at_end.cross(normal_end);
          match.jacobian.segment<3>(6) = s * normal_own;
          match.jacobian.segment<3>(9) = s * scan.points[i].cross(normal_own);
          match.used = true;
        }
      });
    Matrix12 hessian = Matrix12::Zero();
    Vector12 gradient = Vector12::Zero();
    std::size_t used = 0;
    double weights = 0.0;
    for (const Match & match : matches) {
      if (!match.used) {continue;}
      ++used;
      weights += match.weight;
      hessian.noalias() += match.weight * match.jacobian * match.jacobian.transpose();
      gradient.noalias() += match.weight * match.residual * match.jacobian;
    }
    result.correspondences = used;
    result.agreement = weights / static_cast<double>(scan.points.size());
    if (used < options.min_correspondences) {return fail();}
    // The twist near the predicted one.
    hessian.diagonal().tail<6>() += twist_prior;
    gradient.tail<6>() += twist_prior.cwiseProduct(result.twist - predicted);
    // The previous end to this one by the twist; its derivative is close to [1, -1].
    const Tangent gap = (previous.inverse() * result.end).log() - result.twist;
    hessian.diagonal().head<6>() += gap_prior;
    hessian.diagonal().tail<6>() += gap_prior;
    hessian.topRightCorner<6, 6>().diagonal() -= gap_prior;
    hessian.bottomLeftCorner<6, 6>().diagonal() -= gap_prior;
    gradient.head<6>() += gap_prior.cwiseProduct(gap);
    gradient.tail<6>() -= gap_prior.cwiseProduct(gap);
    const Vector12 step = -hessian.ldlt().solve(gradient);
    if (!step.allFinite()) {return fail();}
    result.end = result.end * Sophus::SE3d::exp(step.head<6>());
    result.twist += step.tail<6>();
    result.valid = true;
    const bool settled = reach <= options.end_distance;
    reach = std::max(options.end_distance, reach * 0.7);
    if (settled && step.segment<3>(0).norm() < 3e-3 && step.segment<3>(3).norm() < 3e-4) {break;}
  }
  // Of the last iteration's matches; its step is too small to matter here.
  for (std::size_t i = 0; i < matches.size(); ++i) {
    if (!matches[i].used) {continue;}
    const Eigen::Vector3d normal = result.end.so3() * matches[i].jacobian.segment<3>(0);
    Tangent row;
    row.head<3>() = normal;
    row.tail<3>() = result.end.so3() * matches[i].jacobian.segment<3>(3);
    result.information.noalias() += row * row.transpose();
  }
  result.information /= static_cast<double>(std::max<std::size_t>(result.correspondences, 1));
  return result;
}

std::vector<std::string> use_without_imu(rko_lio::driver::DriverConfig & config)
{
  std::vector<std::string> changed;
  const auto off = [&changed](auto & value, const char * name) {
      using Value = std::decay_t<decltype(value)>;
      if (value > Value{}) {changed.emplace_back(name);}
      value = Value{};
    };
  auto & lio = config.lio;
  off(lio.initialization_phase, "initialization_phase");
  off(lio.gravity_window_alignment, "gravity_window_alignment");
  off(lio.relevel_on_reset, "relevel_on_reset");
  off(lio.max_tilt_correction_deg, "max_tilt_correction_deg");
  off(lio.max_yaw_correction_deg, "max_yaw_correction_deg");
  off(lio.gyro_bias_time_constant_sec, "gyro_bias_time_constant_sec");
  off(lio.gyro_bias_start_sec, "gyro_bias_start_sec");
  off(lio.moving_start_gravity_window_sec, "moving_start_gravity_window_sec");
  off(lio.start_standstill_radius, "start_standstill_radius");
  off(lio.output_filter_position_sigma, "output_filter_position_sigma");
  off(lio.gait_speed_prior, "gait_speed_prior");
  off(lio.inertial_window, "inertial_window");
  off(lio.wall_speed_correction, "wall_speed_correction");
  off(lio.vehicle_stall_guard, "vehicle_stall_guard");
  off(lio.kinematic_velocity_gate, "kinematic_velocity_gate");
  off(lio.kinematic_velocity_blend, "kinematic_velocity_blend");
  off(lio.dead_reckon_dropped_scans, "dead_reckon_dropped_scans");
  off(lio.skip_registration_after_gap_sec, "skip_registration_after_gap_sec");
  off(lio.velocity_window_sec, "velocity_window_sec");
  // On by default, so nothing to tell: the tilt regularization, and the integrated gyro samples
  // (the interval's mean rate is exact here).
  lio.min_beta = -1.0;
  lio.samplewise_gyro_deskew = false;
  lio.samplewise_gyro_prediction = false;
  lio.initialization_max_gyro_rad_s = 0.0;
  config.imu_acceleration_unit = "mps2";
  config.extrinsic_imu2base.set = true;
  config.extrinsic_imu2base.pose = Sophus::SE3d();
  return changed;
}

namespace
{

rko_lio::driver::DriverConfig without_imu(
  rko_lio::driver::DriverConfig config, const LidarOnlyDriver::Log & info, const bool use_imu)
{
  std::string names;
  for (const auto & name : use_without_imu(config)) {
    if (use_imu && name == "initialization_phase") {continue;}  // always levels the first scan
    names += (names.empty() ? "" : ", ") + name;
  }
  if (!names.empty() && info) {
    info((use_imu ? "plane_odometry: not used: " : "no IMU: not used: ") + names);
  }
  return config;
}

// RKO-LIO gets every scan deskewed, stamped at its last point, with the elevation offset corrected.
rko_lio::driver::DriverConfig for_deskewed(rko_lio::driver::DriverConfig config, const bool use_imu)
{
  config.lio.initialization_phase = use_imu;  // the first scan's attitude, see register_first_scan
  config.lio.deskew = false;
  // estimate_scan_motion has registered the scan against the same map, point to plane. RKO-LIO's
  // point-to-point iterations after it gain nothing (docs/research/lidar-only-odometry-2026-12.md)
  // and take a third of the time. The covariance comes from estimate_scan_motion as well, so its
  // map needs no normals.
  config.lio.max_iterations = 0;
  config.lio.localizability_weighting = false;
  config.lio.close_scene_max_median_range = 0.0;
  config.lio.lidar_elevation_offset_deg = 0.0;
  config.timestamp_proc_config.offset_seconds = 0.0;
  return config;
}

}  // namespace

LidarOnlyDriver::LidarOnlyDriver(
  rko_lio::driver::DriverConfig config, rko_lio::driver::OfflineDriver::OutputCallback on_output,
  Log info, Log warn, const bool use_imu)
: use_imu_(use_imu),
  imu2base_(config.extrinsic_imu2base.pose.so3()),
  acceleration_unit_(config.imu_acceleration_unit),
  config_(without_imu(std::move(config), info, use_imu)),
  driver_(for_deskewed(config_, use_imu),
    [this, on_output = std::move(on_output)](const rko_lio::driver::OdometryOutput & output) {
      on_output(config_.lio.point_to_plane_diagnostics ? output : with_covariance(output));
    }, info, [warn](const std::string & message) {
      // The scans are deskewed before the driver gets them.
      if (warn && message.rfind("Deskewing is disabled", 0) != 0) {warn(message);}
    }),
  warn_(warn),
  coarse_map_(kCoarseVoxel, config_.lio.max_range, kCoarsePoints)
{
}

rko_lio::driver::OdometryOutput LidarOnlyDriver::with_covariance(
  rko_lio::driver::OdometryOutput output) const
{
  // What RKO-LIO's point_to_plane_diagnostics would have put there.
  rko_lio::core::State state = driver_.lio().lidar_state;
  if (state.icp_diagnostics) {
    state.icp_diagnostics->plane_computed = true;
    state.icp_diagnostics->plane_H = motion_.information;
    state.icp_diagnostics->plane_correspondences = motion_.valid ? motion_.correspondences : 0;
  }
  output.pose_covariance = rko_lio::driver::pose_covariance_from_state(state);
  output.twist_covariance = rko_lio::driver::twist_covariance_from_state(
    state, *config_.extrinsic_lidar2base, config_.twist_covariance);
  return output;
}

TimedPoints LidarOnlyDriver::timed_points(
  const rko_lio::core::Vector3dVector & scan, const rko_lio::core::Timestamps & times,
  const Nsec start) const
{
  const Sophus::SE3d & lidar2base = *config_.extrinsic_lidar2base;
  const double interval = to_seconds(times.max - start);
  const double min2 = config_.lio.min_range * config_.lio.min_range;
  const double max2 = config_.lio.max_range * config_.lio.max_range;
  TimedPoints result;
  result.points.reserve(scan.size());
  result.fractions.reserve(scan.size());
  for (std::size_t i = 0; i < scan.size(); ++i) {
    const Eigen::Vector3d point = lidar2base * scan[i];
    const double range2 = point.squaredNorm();
    if (!(range2 > min2 && range2 < max2)) {continue;}
    result.points.push_back(point);
    result.fractions.push_back(to_seconds(times.times[i] - start) / interval);
  }
  return result;
}

ScanMotion LidarOnlyDriver::scan_motion(
  const TimedPoints & scan, const double interval, const std::optional<Sophus::SO3d> & turn)
{
  Tangent predicted = velocity_ * interval;
  if (turn) {predicted.tail<3>() = turn->log();}
  const TimedPoints dense = thin(scan, kMinKeypointVoxel);
  TimedPoints keypoints;
  for (double voxel = kKeypointVoxel; voxel >= kMinKeypointVoxel; voxel *= 0.5) {
    keypoints = thin(dense, voxel);
    if (keypoints.points.size() >= kEnoughKeypoints) {break;}
  }
  const auto & lio = driver_.lio();
  ScanMotionOptions options;
  options.twist_translation_sigma = 0.5 * kAccelerationSigma * interval * interval;
  options.twist_rotation_sigma = 0.5 * kAngularAccelerationSigma * interval * interval;
  if (lio.poses_with_timestamps.size() < 2) {
    // The first motion can be anything; the predicted one is zero.
    options.start_distance = kStartDistance;
    options.max_iterations = 40;
    options.twist_translation_sigma = 10.0;
    options.twist_rotation_sigma = 1.0;
  }
  if (turn) {
    options.twist_rotation_sigma = kGyroRateSigma * interval;
    options.gap_rotation_sigma = kGyroGapSigma;
  }
  ScanMotion motion =
    estimate_scan_motion(coarse_map_, lio.lidar_state.pose, keypoints, predicted, options);
  // Handheld, a step can turn a yaw rate of +70 deg/s into -20 deg/s from one scan to the next, and
  // the search from the constant-velocity prediction then settles in the wrong place, with fewer
  // points on the planes than usual. Such a scan is tried from other headings as well.
  if (!turn && (!motion.valid || motion.agreement < kUsualShare * usual_agreement_)) {
    const Eigen::Vector3d up =
      lio.lidar_state.pose.so3().inverse() * Eigen::Vector3d::UnitZ();
    for (const double degrees : {0.0, -5.0, 5.0, -10.0, 10.0, -15.0, 15.0}) {
      ScanMotion start;
      start.twist = predicted;
      start.twist.tail<3>() = up * (degrees * M_PI / 180.0);
      start.end = lio.lidar_state.pose * Sophus::SE3d::exp(start.twist);
      const ScanMotion other = estimate_scan_motion(
        coarse_map_, lio.lidar_state.pose, keypoints, predicted, options, &start);
      if (other.valid && (!motion.valid || other.agreement > motion.agreement)) {motion = other;}
    }
  }
  if (motion.valid) {
    usual_agreement_ = usual_agreement_ > 0.0 ?
      usual_agreement_ + 0.1 * (motion.agreement - usual_agreement_) : motion.agreement;
  }
  // Then against RKO-LIO's local map, whose finer points the scan has to agree with.
  TimedPoints fine;
  for (double voxel = kKeypointVoxel; voxel >= kMinKeypointVoxel; voxel *= 0.7) {
    fine = thin(dense, voxel);
    if (fine.points.size() >= kEnoughFineKeypoints) {break;}
  }
  options.start_distance = options.end_distance = 2.0 * config_.lio.voxel_size;
  const ScanMotion better = estimate_scan_motion(
    lio.map, lio.lidar_state.pose, fine, predicted, options, motion.valid ? &motion : nullptr);
  if (better.valid) {motion = better;}
  if (!motion.valid) {++predicted_scans_;}
  return motion;
}

void LidarOnlyDriver::add_deskewed(
  const rko_lio::driver::PointCloudView & cloud, const rko_lio::core::Vector3dVector & points,
  const Nsec end)
{
  using rko_lio::driver::PointField;
  rko_lio::driver::PointCloudView view = cloud;
  // Only the coordinates change: the other fields are for the intensity features.
  deskewed_data_.assign(cloud.data, cloud.data + cloud.data_size);
  view.data = deskewed_data_.data();
  for (const PointField & field : cloud.fields) {
    const int axis = field.name == "x" ? 0 : field.name == "y" ? 1 : field.name == "z" ? 2 : -1;
    if (axis < 0) {continue;}
    std::uint8_t * out = deskewed_data_.data() + field.offset;
    for (const Eigen::Vector3d & point : points) {
      if (field.datatype == PointField::FLOAT64) {
        std::memcpy(out, &point[axis], sizeof(double));
      } else {
        const float value = static_cast<float>(point[axis]);
        std::memcpy(out, &value, sizeof(float));
      }
      out += cloud.point_step;
    }
  }
  driver_.add_lidar(view, end);
}

void LidarOnlyDriver::feed_motion(const Sophus::SE3d & pose, const Nsec end)
{
  const auto & lio = driver_.lio();
  const double interval = to_seconds(end - lio.lidar_state.time);
  const Tangent motion = (lio.lidar_state.pose.inverse() * pose).log();
  // RKO-LIO predicts exp([v dt + a dt^2 / 2, w dt]) from the last scan's velocity v and the means
  // of the samples since then: a is the compensated acceleration, w the angular rate.
  const Eigen::Vector3d rate = motion.tail<3>() / interval;
  const Eigen::Vector3d acceleration =
    2.0 * (motion.head<3>() / interval - lio.lidar_state.velocity) / interval;
  // Samples of a scan RKO-LIO dropped, and the one that is still waiting in the driver, count in
  // the means as well; the new samples make up for them.
  auto stats = lio.interval_stats;
  auto state = lio.imu_state.time > Nsec{0} ? lio.imu_state : lio.lidar_state;
  const Eigen::Vector3d gravity = rko_lio::core::gravity();
  const auto advance = [&](const rko_lio::core::ImuControl & sample) {
      const Eigen::Vector3d compensated =
        sample.acceleration + state.pose.so3().inverse() * gravity;
      stats.update(sample.angular_velocity, sample.acceleration, compensated);
      state.pose.so3() *=
        Sophus::SO3d::exp(sample.angular_velocity * to_seconds(sample.time - state.time));
      state.time = sample.time;
    };
  advance(waiting_sample_);
  const double before = stats.imu_count;
  const Eigen::Vector3d sample_rate =
    ((before + kSamplesPerScan) * rate - stats.angular_velocity_sum) / kSamplesPerScan;
  const Eigen::Vector3d sample_acceleration =
    ((before + kSamplesPerScan) * acceleration - stats.body_acceleration_sum) / kSamplesPerScan;
  const Nsec begin = state.time;
  const auto add = [&](const Nsec time, const Eigen::Vector3d & a, const Eigen::Vector3d & w) {
      rko_lio::core::ImuControl sample;
      sample.time = time;
      sample.angular_velocity = w;
      sample.acceleration = a - state.pose.so3().inverse() * gravity;
      driver_.add_imu(sample.time, sample.acceleration, sample.angular_velocity);
      return sample;
    };
  for (int i = 1; i <= kSamplesPerScan; ++i) {
    // The last one is 1 ns before the end: the driver takes the samples older than the last point.
    const Nsec time = begin + (end - kAfterScan - begin) * i / kSamplesPerScan;
    advance(add(time, sample_acceleration, sample_rate));
  }
  // This one starts the registration.
  waiting_sample_ = add(end + kAfterScan, Eigen::Vector3d::Zero(), rate);
}

std::optional<LidarOnlyDriver::Scan> LidarOnlyDriver::read_scan(
  const rko_lio::driver::PointCloudView & cloud, const Nsec header_stamp) const
{
  Scan scan;
  try {
    std::tie(scan.times, scan.points) = rko_lio::driver::process_lidar_frame(
      cloud, header_stamp, config_.lio.deskew, config_.timestamp_proc_config);
  } catch (const std::invalid_argument & error) {
    if (warn_) {warn_(std::string("dropping frame: ") + error.what());}
    return std::nullopt;
  }
  if (config_.lio.lidar_elevation_offset_deg != 0.0) {
    scan.points = rko_lio::core::correct_elevation_offset(
      scan.points, config_.lio.lidar_elevation_offset_deg * M_PI / 180.0);
  }
  scan.cloud = cloud;
  return scan;
}

void LidarOnlyDriver::add_lidar(
  const rko_lio::driver::PointCloudView & cloud, const Nsec header_stamp)
{
  std::optional<Scan> scan = read_scan(cloud, header_stamp);
  if (!scan) {return;}
  if (!use_imu_) {
    register_scan(*scan);
    return;
  }
  if (scans_.size() >= kMaxWaitingScans) {
    if (warn_) {warn_("dropping frame: no IMU samples for the scans that wait");}
    scans_.pop_front();
  }
  scan->data.assign(cloud.data, cloud.data + cloud.data_size);
  scan->cloud.data = scan->data.data();
  scans_.push_back(std::move(*scan));
  register_waiting_scans();
}

void LidarOnlyDriver::add_imu(
  const Nsec time, const Eigen::Vector3d & acceleration, const Eigen::Vector3d & angular_velocity)
{
  if (!use_imu_) {throw std::logic_error("add_imu: the odometry runs without an IMU");}
  if (!acceleration.allFinite() || !angular_velocity.allFinite()) {return;}
  if (!imu_.empty() && time <= imu_.back().time) {return;}
  if (!(acceleration_scale_ > 0.0)) {
    acceleration_scale_ =
      rko_lio::core::acceleration_scale(acceleration_unit_, acceleration.norm());
  }
  rko_lio::core::ImuControl sample;
  sample.time = time;
  sample.acceleration = imu2base_ * (acceleration_scale_ * acceleration);
  sample.angular_velocity = imu2base_ * angular_velocity;
  imu_.push_back(sample);
  register_waiting_scans();
}

void LidarOnlyDriver::register_waiting_scans()
{
  while (!scans_.empty()) {
    const bool first = !(driver_.lio().lidar_state.time > Nsec{0});
    const Nsec end = scans_.front().times.max;
    if (imu_.empty() || imu_.back().time <= end + (first ? kLevelWindow : Nsec{0})) {break;}
    if (first && imu_.front().time > end) {  // no attitude to start with
      scans_.pop_front();
      continue;
    }
    Scan scan = std::move(scans_.front());  // its cloud still points to its data
    scans_.pop_front();
    register_scan(scan);
    // The sample before the last scan's end reaches into the next interval.
    const Nsec last = driver_.lio().lidar_state.time;
    while (imu_.size() > 1 && imu_[1].time <= last) {imu_.pop_front();}
  }
  // A log whose scans start late: only the samples around the first one are needed.
  if (scans_.empty() && !(driver_.lio().lidar_state.time > Nsec{0})) {
    while (imu_.size() > 1 && imu_.front().time < imu_.back().time - 10 * kLevelWindow) {
      imu_.pop_front();
    }
  }
}

std::optional<Sophus::SO3d> LidarOnlyDriver::gyro_turn(const Nsec begin, const Nsec end) const
{
  if (imu_.empty() || !(end > begin)) {return std::nullopt;}
  Sophus::SO3d turn;
  Nsec at = begin;
  // Each sample's rate until the next one.
  for (std::size_t i = 0; i < imu_.size() && at < end; ++i) {
    const Nsec until = i + 1 < imu_.size() ? std::min(imu_[i + 1].time, end) : end;
    if (until <= at) {continue;}
    if (until - at > kMaxImuGap) {return std::nullopt;}
    turn *= Sophus::SO3d::exp((imu_[i].angular_velocity - gyro_bias_) * to_seconds(until - at));
    at = until;
  }
  return turn;
}

Eigen::Vector3d LidarOnlyDriver::upwards(const Nsec time) const
{
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (const auto & sample : imu_) {
    if (sample.time < time - kLevelWindow || sample.time > time + kLevelWindow) {continue;}
    const bool before = sample.time < time;
    const auto turn = before ? gyro_turn(sample.time, time) : gyro_turn(time, sample.time);
    const Eigen::Vector3d & force = sample.acceleration;
    sum += !turn ? force : before ? Eigen::Vector3d(turn->inverse() * force) : *turn * force;
  }
  return sum;
}

void LidarOnlyDriver::register_first_scan(Scan & scan)
{
  // Nothing tells its motion yet: it is taken as it is.
  const auto & lio = driver_.lio();
  const Nsec end = scan.times.max;
  const auto add = [&](const Nsec time, const Eigen::Vector3d & force) {
      waiting_sample_.time = time;
      waiting_sample_.acceleration = force;
      waiting_sample_.angular_velocity.setZero();
      driver_.add_imu(time, waiting_sample_.acceleration, waiting_sample_.angular_velocity);
    };
  const Eigen::Vector3d gravity = rko_lio::core::gravity();
  if (use_imu_) {
    // RKO-LIO takes its attitude from the samples between its first two scans: the same scan twice.
    const Eigen::Vector3d force = upwards(end).normalized() * gravity.norm();
    add_deskewed(scan.cloud, scan.points, end - 4 * kStartStep);
    for (int i = 3; i > 0; --i) {add(end - i * kStartStep, force);}
    add_deskewed(scan.cloud, scan.points, end);
    add(end + kAfterScan, force);
  } else {
    add_deskewed(scan.cloud, scan.points, end);
    add(end + kAfterScan, -gravity);
  }
  std::fill(scan.times.times.begin(), scan.times.times.end(), end);
  coarse_map_.update(
    thin(timed_points(scan.points, scan.times, end - Nsec{1}), kCoarseMapSpacing).points,
    lio.lidar_state.pose);
}

void LidarOnlyDriver::register_scan(Scan & scan)
{
  const auto & lio = driver_.lio();
  rko_lio::core::Timestamps & times = scan.times;
  rko_lio::core::Vector3dVector & points = scan.points;
  const Nsec last = lio.lidar_state.time;
  const bool first = !(last > Nsec{0});
  if (points.empty() || (!first && times.max <= last)) {
    if (warn_) {warn_("dropping frame: empty, or not newer than the last one");}
    return;
  }
  if (first) {
    register_first_scan(scan);
    return;
  }
  const double interval = to_seconds(times.max - last);
  const std::optional<Sophus::SO3d> turn = gyro_turn(last, times.max);
  const ScanMotion motion = motion_ =
    scan_motion(timed_points(points, times, last), interval, turn);
  const Sophus::SE3d & lidar2base = *config_.extrinsic_lidar2base;
  const Sophus::SE3d base2lidar = lidar2base.inverse();
  tbb::parallel_for(
    tbb::blocked_range<std::size_t>(0, points.size(), 1024), [&](const auto & range) {
      for (std::size_t i = range.begin(); i != range.end(); ++i) {
        const double s = -to_seconds(times.max - times.times[i]) / interval;
        if (s != 0.0) {
          points[i] = base2lidar * (Sophus::SE3d::exp(s * motion.twist) * (lidar2base * points[i]));
        }
      }
    });
  add_deskewed(scan.cloud, points, times.max);
  const Sophus::SO3d before = lio.lidar_state.pose.so3();
  feed_motion(motion.end, times.max);
  if (lio.lidar_state.time != times.max) {return;}  // not registered: the next scan tries again
  velocity_ = motion.twist / interval;
  if (turn && motion.valid) {
    const Eigen::Vector3d missed =
      (*turn * (before.inverse() * motion.end.so3()).inverse()).log() / interval;
    gyro_bias_ += std::min(1.0, interval / kGyroBiasTime) * missed;
    gyro_bias_ = gyro_bias_.cwiseMax(-kMaxGyroBias).cwiseMin(kMaxGyroBias);
  }
  std::fill(times.times.begin(), times.times.end(), times.max);
  coarse_map_.update(
    thin(timed_points(points, times, last), kCoarseMapSpacing).points, lio.lidar_state.pose);
}

}  // namespace lidarslam_core
