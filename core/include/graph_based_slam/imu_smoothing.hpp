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
//    copyright notice, this list of conditions and the following
//    disclaimer in the documentation and/or other materials provided
//    with the distribution.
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

#ifndef GRAPH_BASED_SLAM__IMU_SMOOTHING_HPP_
#define GRAPH_BASED_SLAM__IMU_SMOOTHING_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Cholesky>  // NOLINT(build/include_order)
#include <Eigen/Core>  // NOLINT(build/include_order)
#include <Eigen/Geometry>  // NOLINT(build/include_order)
#include <Eigen/StdVector>  // NOLINT(build/include_order)

namespace graphslam
{
namespace imu_smoothing
{

/**
 * The odometry's trajectory and all IMU samples of a run solved together: keyframes about a second
 * apart, each with a pose, a velocity and the accelerometer and gyro biases, joined by the
 * odometry's relative poses and by the preintegrated IMU (Forster et al., "On-Manifold
 * Preintegration for Real-Time Visual-Inertial Odometry", T-RO 2017). Gravity makes roll and pitch
 * observable at every keyframe, so the slow tilt of a LiDAR odometry, which bends the height of a
 * map, is taken out before the pose graph sees the odometry. The trajectory that comes out is
 * level; its heading and origin are those of the odometry's first pose.
 *
 * The normal equations are block tridiagonal: the time is linear in the length of the run.
 */
struct Config
{
  double keyframe_sec = 1.0;
  // The odometry's relative poses, random walks: [rad/sqrt(s)] and [m/sqrt(s)]. The rotation one is
  // the balance that matters: too small keeps the odometry's tilt, too large lets the IMU's errors
  // bend the height.
  double odometry_rotation_noise = 0.001;
  double odometry_translation_noise = 0.01;
  // The IMU between keyframes, with what the vibration and the integration add: [rad/sqrt(s)] and
  // [m/s/sqrt(s)]. A data sheet's noise density is far below them.
  double gyro_noise = 0.003;
  double accel_noise = 0.1;
  // Biases: how far from zero, and how much they wander (nearly constant).
  double accel_bias = 0.1;
  double gyro_bias = 0.02;
  double accel_bias_walk = 1.0e-4;
  double gyro_bias_walk = 1.0e-5;
  double gravity = 9.81;
  // IMU samples further apart than this do not span the time between them.
  double max_imu_gap_sec = 0.1;
  int max_iterations = 15;
};

struct ImuSample
{
  double stamp_sec = 0.0;
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();   // [rad/s]
  Eigen::Vector3d accel = Eigen::Vector3d::Zero();  // [m/s^2] or [g]: read from the size
};

struct StampedPose
{
  double stamp_sec = 0.0;
  Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
};

namespace detail
{

using State = Eigen::Matrix<double, 15, 1>;
using Block = Eigen::Matrix<double, 15, 15>;
using Blocks = std::vector<Block, Eigen::aligned_allocator<Block>>;
enum { kPhi = 0, kPos = 3, kVel = 6, kAccelBias = 9, kGyroBias = 12 };

inline Eigen::Matrix3d skew(const Eigen::Vector3d & v)
{
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

inline Eigen::Matrix3d expSo3(const Eigen::Vector3d & v)
{
  const double angle = v.norm();
  if (angle < 1.0e-10) {
    return Eigen::Matrix3d::Identity() + skew(v);
  }
  return Eigen::AngleAxisd(angle, v / angle).toRotationMatrix();
}

inline Eigen::Vector3d logSo3(const Eigen::Matrix3d & m)
{
  Eigen::Quaterniond q(m);
  if (q.w() < 0.0) {
    q.coeffs() *= -1.0;
  }
  const double sine = q.vec().norm();
  if (sine < 1.0e-10) {
    return 2.0 * q.vec();
  }
  return q.vec() * (2.0 * std::atan2(sine, q.w()) / sine);
}

inline Eigen::Matrix3d rightJacobian(const Eigen::Vector3d & v)
{
  const double a = v.norm();
  const Eigen::Matrix3d s = skew(v);
  if (a < 1.0e-5) {
    return Eigen::Matrix3d::Identity() - 0.5 * s;
  }
  return Eigen::Matrix3d::Identity() - (1.0 - std::cos(a)) / (a * a) * s +
         (a - std::sin(a)) / (a * a * a) * s * s;
}

inline Eigen::Matrix3d inverseRightJacobian(const Eigen::Vector3d & v)
{
  const double a = v.norm();
  const Eigen::Matrix3d s = skew(v);
  if (a < 1.0e-4) {
    return Eigen::Matrix3d::Identity() + 0.5 * s;
  }
  return Eigen::Matrix3d::Identity() + 0.5 * s +
         (1.0 / (a * a) - (1.0 + std::cos(a)) / (2.0 * a * std::sin(a))) * s * s;
}

struct Preintegration
{
  bool valid = false;
  double dt = 0.0;
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Matrix3d rotation_gyro = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d velocity_accel = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d velocity_gyro = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d position_accel = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d position_gyro = Eigen::Matrix3d::Zero();
};

inline ImuSample interpolate(const ImuSample & a, const ImuSample & b, double stamp_sec)
{
  const double ratio = (stamp_sec - a.stamp_sec) / (b.stamp_sec - a.stamp_sec);
  ImuSample out;
  out.stamp_sec = stamp_sec;
  out.gyro = (1.0 - ratio) * a.gyro + ratio * b.gyro;
  out.accel = (1.0 - ratio) * a.accel + ratio * b.accel;
  return out;
}

// The samples (increasing stamps) between begin and end; invalid when a gap leaves part uncovered.
inline Preintegration preintegrate(
  const std::vector<ImuSample> & samples, double begin, double end,
  const Eigen::Vector3d & accel_bias, const Eigen::Vector3d & gyro_bias, double max_gap)
{
  Preintegration out;
  out.dt = end - begin;
  const auto earlier = [](const ImuSample & sample, double stamp) {
      return sample.stamp_sec < stamp;
    };
  // The first sample at or after begin, and the first at or after end.
  const auto first = std::lower_bound(samples.begin(), samples.end(), begin, earlier);
  const auto last = std::lower_bound(first, samples.end(), end, earlier);
  if (first == samples.begin() || last == samples.end()) {
    return out;
  }
  for (auto it = first; ; ++it) {
    if (it->stamp_sec - (it - 1)->stamp_sec > max_gap) {
      return out;
    }
    if (it == last) {
      break;
    }
  }
  ImuSample previous = interpolate(*(first - 1), *first, begin);
  for (auto it = first; ; ++it) {
    const ImuSample next = it == last ? interpolate(*(it - 1), *it, end) : *it;
    const double h = next.stamp_sec - previous.stamp_sec;
    if (h > 0.0) {
      const Eigen::Vector3d gyro = 0.5 * (previous.gyro + next.gyro) - gyro_bias;
      const Eigen::Vector3d accel = 0.5 * (previous.accel + next.accel) - accel_bias;
      const Eigen::Matrix3d mid = out.rotation * expSo3(0.5 * h * gyro);
      const Eigen::Matrix3d turned = mid * skew(accel) * out.rotation_gyro;
      const Eigen::Matrix3d step = expSo3(h * gyro);
      out.position += h * out.velocity + 0.5 * h * h * mid * accel;
      out.position_accel += h * out.velocity_accel - 0.5 * h * h * mid;
      out.position_gyro += h * out.velocity_gyro - 0.5 * h * h * turned;
      out.velocity += h * mid * accel;
      out.velocity_accel -= h * mid;
      out.velocity_gyro -= h * turned;
      out.rotation_gyro = step.transpose() * out.rotation_gyro - h * rightJacobian(h * gyro);
      out.rotation = out.rotation * step;
    }
    previous = next;
    if (it == last) {
      break;
    }
  }
  out.valid = true;
  return out;
}

struct Keyframe
{
  double stamp_sec = 0.0;
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
};

// Gauss-Newton equations of a chain: a diagonal block per keyframe, one to the next, a gradient.
struct ChainSystem
{
  Blocks diagonal;
  Blocks next;
  std::vector<State, Eigen::aligned_allocator<State>> gradient;
  double cost = 0.0;

  explicit ChainSystem(std::size_t size)
  : diagonal(size, Block::Zero()), next(size, Block::Zero()), gradient(size, State::Zero()) {}

  // residual with its Jacobians to keyframes k and k + 1, weighted by 1 / sigma.
  void add(
    std::size_t k, const Eigen::Vector3d & residual, const Eigen::Matrix<double, 3, 15> & j0,
    const Eigen::Matrix<double, 3, 15> & j1, double sigma)
  {
    const double w = 1.0 / (sigma * sigma);
    diagonal[k].noalias() += w * j0.transpose() * j0;
    diagonal[k + 1U].noalias() += w * j1.transpose() * j1;
    next[k].noalias() += w * j0.transpose() * j1;
    gradient[k].noalias() += w * j0.transpose() * residual;
    gradient[k + 1U].noalias() += w * j1.transpose() * residual;
    cost += w * residual.squaredNorm();
  }

  void addPrior(
    std::size_t k, const Eigen::Vector3d & residual, const Eigen::Matrix<double, 3, 15> & j,
    double sigma)
  {
    const double w = 1.0 / (sigma * sigma);
    diagonal[k].noalias() += w * j.transpose() * j;
    gradient[k].noalias() += w * j.transpose() * residual;
    cost += w * residual.squaredNorm();
  }

  // The step minimizing the linearized cost; false when a block is singular.
  bool solve(std::vector<State, Eigen::aligned_allocator<State>> & step) const
  {
    const std::size_t size = diagonal.size();
    Blocks carry(size);
    step.assign(size, State::Zero());
    Block reduced = diagonal[0];
    State right = -gradient[0];
    for (std::size_t k = 0; k < size; ++k) {
      const Eigen::LLT<Block> factor(reduced);
      if (factor.info() != Eigen::Success) {
        return false;
      }
      step[k] = factor.solve(right);
      if (k + 1U < size) {
        carry[k] = factor.solve(next[k]);
        reduced = diagonal[k + 1U] - next[k].transpose() * carry[k];
        right = -gradient[k + 1U] - next[k].transpose() * step[k];
      }
    }
    for (std::size_t k = size - 1U; k-- > 0U; ) {
      step[k] -= carry[k] * step[k + 1U];
    }
    return std::all_of(
      step.begin(), step.end(), [](const State & s) {return s.allFinite();});
  }
};

}  // namespace detail

struct Result
{
  bool ok = false;
  std::string error;  // why not ok
  std::size_t keyframes = 0U;
  std::size_t spans_without_imu = 0U;
  int iterations = 0;
  double accel_scale = 1.0;  // to m/s^2
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();  // mean over the run
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  double max_rotation = 0.0;  // [rad], the largest change of the odometry's attitude to its first
  double initial_tilt = 0.0;  // [rad], of the odometry's frame against gravity

  // At increasing stamps: the smoothed pose is correction * odometry pose, between two stamps
  // interpolated about the odometry position there.
  std::vector<double> stamps;
  std::vector<StampedPose> odometry;  // body
  std::vector<StampedPose> smoothed;

  Eigen::Isometry3d correct(double stamp_sec, const Eigen::Isometry3d & pose) const
  {
    if (!ok) {
      return pose;
    }
    const auto after = std::upper_bound(stamps.begin(), stamps.end(), stamp_sec);
    const std::size_t k = std::min<std::size_t>(
      after == stamps.begin() ? 0U : static_cast<std::size_t>(after - stamps.begin()) - 1U,
      stamps.size() - 2U);
    const double ratio = std::max(
      0.0, std::min(1.0, (stamp_sec - stamps[k]) / (stamps[k + 1U] - stamps[k])));
    const auto change = [this](std::size_t i) {
        return Eigen::Quaterniond(smoothed[i].rotation * odometry[i].rotation.conjugate());
      };
    const Eigen::Quaterniond a = change(k);
    const Eigen::Quaterniond b = change(k + 1U);
    const auto moved = [&](std::size_t i, const Eigen::Quaterniond & q) {
        return Eigen::Vector3d(
          smoothed[i].translation + q * (pose.translation() - odometry[i].translation));
      };
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.linear() = (a.slerp(ratio, b) * Eigen::Quaterniond(pose.linear())).normalized()
      .toRotationMatrix();
    out.translation() = (1.0 - ratio) * moved(k, a) + ratio * moved(k + 1U, b);
    return out;
  }
};

/**
 * @param odometry body poses, increasing stamps.
 * @param samples of the IMU in its own frame, increasing stamps, on the odometry's clock.
 * @param body_from_imu where the IMU is on the body.
 */
inline Result smooth(
  const std::vector<StampedPose> & odometry, std::vector<ImuSample> samples,
  const Eigen::Isometry3d & body_from_imu, const Config & config)
{
  using detail::Keyframe;
  using Jacobian = Eigen::Matrix<double, 3, 15>;
  Result result;
  const auto failed = [&result](const std::string & why) {
      result.ok = false;
      result.error = why;
      return result;
    };
  if (odometry.size() < 2U || samples.size() < 2U) {
    return failed("no odometry or no IMU samples");
  }
  std::vector<double> norms;
  norms.reserve(samples.size());
  for (const ImuSample & sample : samples) {
    norms.push_back(sample.accel.norm());
  }
  std::nth_element(norms.begin(), norms.begin() + norms.size() / 2U, norms.end());
  const double median = norms[norms.size() / 2U];
  if (median > 0.8 && median < 1.2) {
    result.accel_scale = config.gravity;
    for (ImuSample & sample : samples) {
      sample.accel *= result.accel_scale;
    }
  } else if (!(median > 8.0 && median < 12.0)) {
    return failed("the accelerometer reads neither gravity in m/s^2 nor in g");
  }

  // Keyframes from the first odometry pose to the last.
  const double begin = odometry.front().stamp_sec;
  const double duration = odometry.back().stamp_sec - begin;
  const std::size_t spans = static_cast<std::size_t>(std::floor(duration / config.keyframe_sec));
  if (spans < 2U) {
    return failed("the run is too short");
  }
  const double span = duration / static_cast<double>(spans);
  const Eigen::Matrix3d body_from_imu_rotation = body_from_imu.linear();
  std::vector<Keyframe> measured(spans + 1U);  // the IMU's poses by the odometry
  std::size_t at = 0U;
  for (std::size_t k = 0; k <= spans; ++k) {
    const double stamp = k == spans ? odometry.back().stamp_sec : begin + span * k;
    while (at + 2U < odometry.size() && odometry[at + 1U].stamp_sec < stamp) {
      ++at;
    }
    const StampedPose & a = odometry[at];
    const StampedPose & b = odometry[at + 1U];
    if (!(b.stamp_sec > a.stamp_sec)) {
      return failed("the odometry's stamps do not increase");
    }
    const double ratio = std::max(
      0.0, std::min(1.0, (stamp - a.stamp_sec) / (b.stamp_sec - a.stamp_sec)));
    StampedPose body;
    body.stamp_sec = stamp;
    body.rotation = a.rotation.slerp(ratio, b.rotation).normalized();
    body.translation = (1.0 - ratio) * a.translation + ratio * b.translation;
    result.stamps.push_back(stamp);
    result.odometry.push_back(body);
    measured[k].stamp_sec = stamp;
    measured[k].rotation = body.rotation.toRotationMatrix() * body_from_imu_rotation;
    measured[k].position = body.translation + body.rotation * body_from_imu.translation();
  }
  result.keyframes = measured.size();

  std::vector<Keyframe> state = measured;
  for (std::size_t k = 0; k <= spans; ++k) {
    const std::size_t a = k > 0U ? k - 1U : k;
    const std::size_t b = std::min(k + 1U, spans);
    state[k].velocity = (measured[b].position - measured[a].position) /
      (measured[b].stamp_sec - measured[a].stamp_sec);
  }

  const Eigen::Vector3d gravity(0.0, 0.0, -config.gravity);
  const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
  std::vector<detail::Preintegration> imu(spans);
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();  // of the preintegration
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  const auto integrate = [&]() {
      result.spans_without_imu = 0U;
      for (std::size_t k = 0; k < spans; ++k) {
        imu[k] = detail::preintegrate(
          samples, state[k].stamp_sec, state[k + 1U].stamp_sec, accel_bias, gyro_bias,
          config.max_imu_gap_sec);
        result.spans_without_imu += imu[k].valid ? 0U : 1U;
      }
    };
  integrate();
  if (2U * result.spans_without_imu > spans) {
    return failed("the IMU samples do not cover half of the odometry");
  }

  const auto linearize = [&]() {
      detail::ChainSystem system(spans + 1U);
      for (std::size_t k = 0; k < spans; ++k) {
        const Keyframe & a = state[k];
        const Keyframe & b = state[k + 1U];
        const double dt = b.stamp_sec - a.stamp_sec;
        const double root = std::sqrt(dt);
        const Eigen::Matrix3d a_inverse = a.rotation.transpose();
        const Eigen::Matrix3d b_from_a = b.rotation.transpose() * a.rotation;
        Jacobian j0;
        Jacobian j1;

        // The odometry's relative pose.
        const Eigen::Matrix3d turn = measured[k].rotation.transpose() * measured[k + 1U].rotation;
        Eigen::Vector3d residual = detail::logSo3(turn.transpose() * a_inverse * b.rotation);
        Eigen::Matrix3d j = detail::inverseRightJacobian(residual);
        j0.setZero();
        j1.setZero();
        j0.block<3, 3>(0, detail::kPhi) = -j * b_from_a;
        j1.block<3, 3>(0, detail::kPhi) = j;
        system.add(k, residual, j0, j1, config.odometry_rotation_noise * root);

        Eigen::Vector3d local = a_inverse * (b.position - a.position);
        residual = local - measured[k].rotation.transpose() *
          (measured[k + 1U].position - measured[k].position);
        j0.setZero();
        j1.setZero();
        j0.block<3, 3>(0, detail::kPhi) = detail::skew(local);
        j0.block<3, 3>(0, detail::kPos) = -a_inverse;
        j1.block<3, 3>(0, detail::kPos) = a_inverse;
        system.add(k, residual, j0, j1, config.odometry_translation_noise * root);

        // The biases' walks.
        j0.setZero();
        j1.setZero();
        j0.block<3, 3>(0, detail::kAccelBias) = -identity;
        j1.block<3, 3>(0, detail::kAccelBias) = identity;
        system.add(k, b.accel_bias - a.accel_bias, j0, j1, config.accel_bias_walk * root);
        j0.setZero();
        j1.setZero();
        j0.block<3, 3>(0, detail::kGyroBias) = -identity;
        j1.block<3, 3>(0, detail::kGyroBias) = identity;
        system.add(k, b.gyro_bias - a.gyro_bias, j0, j1, config.gyro_bias_walk * root);

        const detail::Preintegration & pre = imu[k];
        if (!pre.valid) {
          // Nothing of the IMU here: the velocities only have to be determined.
          j0.setZero();
          j1.setZero();
          j0.block<3, 3>(0, detail::kVel) = -identity;
          j1.block<3, 3>(0, detail::kVel) = identity;
          system.add(k, b.velocity - a.velocity, j0, j1, 10.0 * root);
          continue;
        }
        const Eigen::Vector3d dba = a.accel_bias - accel_bias;
        const Eigen::Vector3d dbg = a.gyro_bias - gyro_bias;
        const Eigen::Vector3d turned = pre.rotation_gyro * dbg;
        const Eigen::Matrix3d predicted = pre.rotation * detail::expSo3(turned);
        residual = detail::logSo3(predicted.transpose() * a_inverse * b.rotation);
        j = detail::inverseRightJacobian(residual);
        j0.setZero();
        j1.setZero();
        j0.block<3, 3>(0, detail::kPhi) = -j * b_from_a;
        j0.block<3, 3>(0, detail::kGyroBias) = -j * detail::expSo3(residual).transpose() *
          detail::rightJacobian(turned) * pre.rotation_gyro;
        j1.block<3, 3>(0, detail::kPhi) = j;
        system.add(k, residual, j0, j1, config.gyro_noise * root);

        local = a_inverse * (b.velocity - a.velocity - gravity * dt);
        residual = local - pre.velocity - pre.velocity_accel * dba - pre.velocity_gyro * dbg;
        j0.setZero();
        j1.setZero();
        j0.block<3, 3>(0, detail::kPhi) = detail::skew(local);
        j0.block<3, 3>(0, detail::kVel) = -a_inverse;
        j0.block<3, 3>(0, detail::kAccelBias) = -pre.velocity_accel;
        j0.block<3, 3>(0, detail::kGyroBias) = -pre.velocity_gyro;
        j1.block<3, 3>(0, detail::kVel) = a_inverse;
        system.add(k, residual, j0, j1, config.accel_noise * root);

        local = a_inverse *
          (b.position - a.position - a.velocity * dt - 0.5 * dt * dt * gravity);
        residual = local - pre.position - pre.position_accel * dba - pre.position_gyro * dbg;
        j0.setZero();
        j1.setZero();
        j0.block<3, 3>(0, detail::kPhi) = detail::skew(local);
        j0.block<3, 3>(0, detail::kPos) = -a_inverse;
        j0.block<3, 3>(0, detail::kVel) = -dt * a_inverse;
        j0.block<3, 3>(0, detail::kAccelBias) = -pre.position_accel;
        j0.block<3, 3>(0, detail::kGyroBias) = -pre.position_gyro;
        j1.block<3, 3>(0, detail::kPos) = a_inverse;
        // The interpolated odometry position adds a few millimetres.
        system.add(k, residual, j0, j1, config.accel_noise * dt * root / std::sqrt(3.0) + 0.003);
      }
      // The first pose's origin and heading are the odometry's; its roll and pitch are free.
      Jacobian prior = Jacobian::Zero();
      prior.block<3, 3>(0, detail::kPos) = identity;
      system.addPrior(0U, state[0].position - measured[0].position, prior, 1.0e-3);
      const Eigen::Vector3d turn =
        detail::logSo3(state[0].rotation * measured[0].rotation.transpose());
      prior.setZero();
      prior.block<1, 3>(2, detail::kPhi) = state[0].rotation.row(2);
      system.addPrior(0U, Eigen::Vector3d(0.0, 0.0, turn.z()), prior, 1.0e-3);
      prior.setZero();
      prior.block<3, 3>(0, detail::kAccelBias) = identity;
      system.addPrior(0U, state[0].accel_bias, prior, config.accel_bias);
      prior.setZero();
      prior.block<3, 3>(0, detail::kGyroBias) = identity;
      system.addPrior(0U, state[0].gyro_bias, prior, config.gyro_bias);
      return system;
    };

  bool converged = false;
  bool integrated_again = false;
  std::vector<detail::State, Eigen::aligned_allocator<detail::State>> step;
  for (result.iterations = 0; result.iterations < config.max_iterations; ) {
    ++result.iterations;
    if (!linearize().solve(step)) {
      return failed("the equations have no solution");
    }
    double largest = 0.0;
    for (std::size_t k = 0; k <= spans; ++k) {
      state[k].rotation = Eigen::Quaterniond(
        state[k].rotation * detail::expSo3(step[k].segment<3>(detail::kPhi))).normalized()
        .toRotationMatrix();
      state[k].position += step[k].segment<3>(detail::kPos);
      state[k].velocity += step[k].segment<3>(detail::kVel);
      state[k].accel_bias += step[k].segment<3>(detail::kAccelBias);
      state[k].gyro_bias += step[k].segment<3>(detail::kGyroBias);
      largest = std::max(largest, step[k].head<6>().cwiseAbs().maxCoeff());
    }
    result.accel_bias.setZero();
    result.gyro_bias.setZero();
    for (const Keyframe & keyframe : state) {
      result.accel_bias += keyframe.accel_bias / static_cast<double>(state.size());
      result.gyro_bias += keyframe.gyro_bias / static_cast<double>(state.size());
    }
    if (largest < 1.0e-4) {
      if (integrated_again) {
        converged = true;
        break;
      }
      // Once more with the biases found: their first-order correction is then a small one.
      accel_bias = result.accel_bias;
      gyro_bias = result.gyro_bias;
      integrate();
      integrated_again = true;
    }
  }
  if (!converged) {
    return failed("the solution did not converge");
  }
  if (result.accel_bias.norm() > 10.0 * config.accel_bias ||
    result.gyro_bias.norm() > 5.0 * config.gyro_bias)
  {
    return failed(
      "the biases it takes are not those of an IMU: check extrinsic_imu2base_quat_xyzw_xyz and "
      "the clocks");
  }

  result.smoothed.reserve(state.size());
  for (const Keyframe & keyframe : state) {
    StampedPose body;
    body.stamp_sec = keyframe.stamp_sec;
    body.rotation = Eigen::Quaterniond(
      keyframe.rotation * body_from_imu_rotation.transpose()).normalized();
    body.translation = keyframe.position - body.rotation * body_from_imu.translation();
    result.smoothed.push_back(body);
  }
  // The body starts where the odometry did, also when the IMU beside it was turned about itself.
  const Eigen::Vector3d shift = result.odometry[0].translation - result.smoothed[0].translation;
  for (StampedPose & body : result.smoothed) {
    body.translation += shift;
  }
  const Eigen::Quaterniond first =
    result.smoothed[0].rotation * result.odometry[0].rotation.conjugate();
  result.initial_tilt = std::acos(
    std::max(-1.0, std::min(1.0, (first * Eigen::Vector3d::UnitZ()).z())));
  for (std::size_t k = 0; k <= spans; ++k) {
    const Eigen::Quaterniond change =
      result.smoothed[k].rotation * result.odometry[k].rotation.conjugate();
    result.max_rotation = std::max(result.max_rotation, first.angularDistance(change));
  }
  result.ok = true;
  return result;
}

}  // namespace imu_smoothing
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__IMU_SMOOTHING_HPP_
