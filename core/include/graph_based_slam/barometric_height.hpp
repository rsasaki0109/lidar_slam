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

#ifndef GRAPH_BASED_SLAM__BAROMETRIC_HEIGHT_HPP_
#define GRAPH_BASED_SLAM__BAROMETRIC_HEIGHT_HPP_

// Height from a barometer, as floor evidence for floor_segmentation.hpp (after the barometer
// handling of StrataSLAM, https://github.com/EasyNavigation/StrataSLAM): an elevator ride the
// LiDAR odometry hardly sees (a closed cabin) still changes the air pressure by about 12 Pa/m.
//
// BarometricHeightFilter turns pressure samples into a height relative to the first sample:
//  * Hypsometric equation with a fixed air temperature: h = R T / (g M) ln(p_ref / p).
//  * Optional reference pressure (a static base station): the height is taken against it, which
//    cancels the weather (about 1 hPa, 8 m, over a day).
//  * Spike rejection: a sample further from the last accepted one than
//    max_vertical_speed x dt + jump_margin_m is held back. dt is the longer of the last two
//    sample intervals: a driver that stalls can stamp its old reading late, and the height
//    change of the stall then shows up one sample later.
//  * Pressure steps: when such a jump persists for step_confirm_s (a door, ventilation), it is
//    absorbed into an offset instead of being taken as a height change.
//  * First-order low-pass whose response settles within 1 % in settle_time_s.
// The filtered heights are kept with their stamps; heightAt() interpolates them.
//
// Header-only, C++14, no clock: the same samples give the same heights.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace graphslam
{
namespace barometric_height
{

struct BarometerConfig
{
  double temperature_k{288.15};
  double settle_time_s{2.0};
  double max_vertical_speed_mps{5.0};
  double jump_margin_m{0.6};
  double step_confirm_s{0.5};
  // heightAt() answers within this of the first and last kept sample [s].
  double max_extrapolation_s{1.0};
};

// Height of pressure p above the level of reference pressure p_ref [m].
inline double heightAbove(double pressure_pa, double reference_pa, double temperature_k)
{
  constexpr double kGasConstant = 8.314462618;  // J / (mol K)
  constexpr double kMolarMassAir = 0.0289644;  // kg / mol
  constexpr double kGravity = 9.80665;  // m / s^2
  if (!(pressure_pa > 0.0) || !(reference_pa > 0.0)) {
    return 0.0;
  }
  return kGasConstant * temperature_k / (kGravity * kMolarMassAir) *
         std::log(reference_pa / pressure_pa);
}

struct HeightSample
{
  std::int64_t stamp_ns{0};
  double height_m{0.0};
};

class BarometricHeightFilter
{
public:
  explicit BarometricHeightFilter(const BarometerConfig & config = BarometerConfig())
  : config_(config) {}

  // One pressure sample [Pa], with the reference station's pressure [Pa] when there is one
  // (<= 0: none). Samples must come in stamp order; older or invalid ones are ignored. Returns
  // whether the sample was used (false: invalid, out of order, or held back as a spike).
  bool update(std::int64_t stamp_ns, double pressure_pa, double reference_pa = 0.0)
  {
    if (!(pressure_pa > 0.0) || !std::isfinite(pressure_pa)) {
      return false;
    }
    if (initialized_ && stamp_ns <= last_received_ns_) {
      return false;
    }
    const bool with_reference = reference_pa > 0.0 && std::isfinite(reference_pa);
    if (!initialized_) {
      initialized_ = true;
      uses_reference_ = with_reference;
      origin_pa_ = pressure_pa;
      // Height above the first sample (without reference) or the first sample's height above
      // the reference (with one), so both start at 0.
      origin_offset_m_ = with_reference ?
        heightAbove(pressure_pa, reference_pa, config_.temperature_k) : 0.0;
      last_stamp_ns_ = stamp_ns;
      last_received_ns_ = stamp_ns;
      last_raw_m_ = 0.0;
      filtered_m_ = 0.0;
      samples_.push_back({stamp_ns, 0.0});
      return true;
    }
    if (with_reference != uses_reference_) {
      // A reference that appears or vanishes mid-run would step the height: skip the sample.
      return false;
    }
    const double raw = rawHeight(pressure_pa, reference_pa) - step_offset_m_;
    // The speed gate spans one sample interval (held-back samples included), so a step does not
    // pass as motion just because it was held back for a while.
    // The previous interval counts too: after a stall in an elevator ride the first sample can
    // still carry the old pressure (StrataSLAM's Summit XL recording E3: 0.9 s, then 1.4 m).
    const double interval = static_cast<double>(stamp_ns - last_received_ns_) * 1e-9;
    const double gate_dt = std::max(interval, last_interval_s_);
    last_interval_s_ = interval;
    last_received_ns_ = stamp_ns;
    const double dt = static_cast<double>(stamp_ns - last_stamp_ns_) * 1e-9;
    const double jump = raw - last_raw_m_;
    if (std::abs(jump) > config_.max_vertical_speed_mps * gate_dt + config_.jump_margin_m) {
      if (!pending_ || std::abs(jump - pending_jump_m_) > config_.jump_margin_m) {
        pending_ = true;
        pending_since_ns_ = stamp_ns;
        pending_jump_m_ = jump;
        return false;
      }
      if (static_cast<double>(stamp_ns - pending_since_ns_) * 1e-9 < config_.step_confirm_s) {
        return false;
      }
      // A persistent step: the air pressure changed, not the height.
      step_offset_m_ += jump;
      ++absorbed_steps_;
      pending_ = false;
      accept(stamp_ns, raw - jump, dt);
      return true;
    }
    if (pending_) {
      ++rejected_spikes_;
      pending_ = false;
    }
    accept(stamp_ns, raw, dt);
    return true;
  }

  bool initialized() const {return initialized_;}
  double height() const {return filtered_m_;}
  const std::vector<HeightSample> & samples() const {return samples_;}
  int absorbedSteps() const {return absorbed_steps_;}
  int rejectedSpikes() const {return rejected_spikes_;}

  // The filtered height at stamp_ns, linearly interpolated between kept samples. False when
  // there are none or stamp_ns is further than max_extrapolation_s outside them.
  bool heightAt(std::int64_t stamp_ns, double & height_m) const
  {
    if (samples_.empty()) {
      return false;
    }
    const std::int64_t slack = static_cast<std::int64_t>(config_.max_extrapolation_s * 1e9);
    if (stamp_ns < samples_.front().stamp_ns - slack ||
      stamp_ns > samples_.back().stamp_ns + slack)
    {
      return false;
    }
    const auto after = std::lower_bound(
      samples_.begin(), samples_.end(), stamp_ns,
      [](const HeightSample & s, std::int64_t t) {return s.stamp_ns < t;});
    if (after == samples_.begin()) {
      height_m = after->height_m;
      return true;
    }
    if (after == samples_.end()) {
      height_m = samples_.back().height_m;
      return true;
    }
    const HeightSample & a = *(after - 1);
    const HeightSample & b = *after;
    const double w = static_cast<double>(stamp_ns - a.stamp_ns) /
      static_cast<double>(b.stamp_ns - a.stamp_ns);
    height_m = a.height_m + w * (b.height_m - a.height_m);
    return true;
  }

private:
  double rawHeight(double pressure_pa, double reference_pa) const
  {
    return uses_reference_ ?
           heightAbove(pressure_pa, reference_pa, config_.temperature_k) - origin_offset_m_ :
           heightAbove(pressure_pa, origin_pa_, config_.temperature_k);
  }

  void accept(std::int64_t stamp_ns, double raw, double dt)
  {
    // 1 % of a step remains after ln(100) time constants.
    const double tau = std::max(1e-6, config_.settle_time_s) / std::log(100.0);
    const double alpha = 1.0 - std::exp(-std::max(0.0, dt) / tau);
    filtered_m_ += alpha * (raw - filtered_m_);
    last_raw_m_ = raw;
    last_stamp_ns_ = stamp_ns;
    samples_.push_back({stamp_ns, filtered_m_});
  }

  BarometerConfig config_;
  bool initialized_{false};
  bool uses_reference_{false};
  double origin_pa_{0.0};
  double origin_offset_m_{0.0};
  double step_offset_m_{0.0};
  std::int64_t last_stamp_ns_{0};
  std::int64_t last_received_ns_{0};
  double last_interval_s_{0.0};
  double last_raw_m_{0.0};
  double filtered_m_{0.0};
  bool pending_{false};
  std::int64_t pending_since_ns_{0};
  double pending_jump_m_{0.0};
  int absorbed_steps_{0};
  int rejected_spikes_{0};
  std::vector<HeightSample> samples_;
};

}  // namespace barometric_height
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__BAROMETRIC_HEIGHT_HPP_
