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

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "graph_based_slam/barometric_height.hpp"

namespace
{

using graphslam::barometric_height::BarometerConfig;
using graphslam::barometric_height::BarometricHeightFilter;
using graphslam::barometric_height::heightAbove;

constexpr double kSeaLevelPa = 101325.0;
constexpr double kTemperature = 288.15;

// The pressure `height` above a level at pressure `base` (inverse of heightAbove).
double pressureAt(double height, double base = kSeaLevelPa)
{
  const double scale = 8.314462618 * kTemperature / (9.80665 * 0.0289644);
  return base * std::exp(-height / scale);
}

std::int64_t ns(double seconds) {return static_cast<std::int64_t>(seconds * 1e9);}

TEST(BarometricHeight, HypsometricConversion)
{
  EXPECT_NEAR(heightAbove(pressureAt(3.0), kSeaLevelPa, kTemperature), 3.0, 1e-9);
  // About 12 Pa per metre near sea level.
  const double pa_per_m = kSeaLevelPa - pressureAt(1.0);
  EXPECT_NEAR(pa_per_m, 12.0, 0.2);
  EXPECT_EQ(heightAbove(-1.0, kSeaLevelPa, kTemperature), 0.0);
}

TEST(BarometricHeight, TracksAnElevatorRideAndSettles)
{
  BarometricHeightFilter filter;
  double t = 0.0;
  // 5 s still, a 3 m ride at 1.5 m/s, 5 s still; 25 Hz.
  for (; t < 5.0; t += 0.04) {
    ASSERT_TRUE(filter.update(ns(t), pressureAt(0.0)));
  }
  for (double h = 0.0; h < 3.0; h += 1.5 * 0.04, t += 0.04) {
    ASSERT_TRUE(filter.update(ns(t), pressureAt(h)));
  }
  const double ride_end = t;
  for (; t < ride_end + 5.0; t += 0.04) {
    ASSERT_TRUE(filter.update(ns(t), pressureAt(3.0)));
  }
  EXPECT_NEAR(filter.height(), 3.0, 0.03);
  EXPECT_EQ(filter.absorbedSteps(), 0);
  double before = -1.0;
  ASSERT_TRUE(filter.heightAt(ns(2.0), before));
  EXPECT_NEAR(before, 0.0, 1e-9);
  double after = 0.0;
  ASSERT_TRUE(filter.heightAt(ns(ride_end + 4.0), after));
  EXPECT_NEAR(after, 3.0, 0.05);
}

TEST(BarometricHeight, RejectsASpike)
{
  BarometricHeightFilter filter;
  double t = 0.0;
  for (; t < 3.0; t += 0.04) {
    filter.update(ns(t), pressureAt(0.0));
  }
  EXPECT_FALSE(filter.update(ns(t), pressureAt(5.0)));  // one sample 5 m off
  t += 0.04;
  for (; t < 6.0; t += 0.04) {
    EXPECT_TRUE(filter.update(ns(t), pressureAt(0.0)));
  }
  EXPECT_NEAR(filter.height(), 0.0, 1e-9);
  EXPECT_EQ(filter.rejectedSpikes(), 1);
  EXPECT_EQ(filter.absorbedSteps(), 0);
}

TEST(BarometricHeight, AbsorbsAPersistentPressureStep)
{
  BarometricHeightFilter filter;
  double t = 0.0;
  for (; t < 3.0; t += 0.04) {
    filter.update(ns(t), pressureAt(0.0));
  }
  // A door opens: +15 Pa (about -1.25 m) for good.
  const double step_pa = 15.0;
  for (; t < 8.0; t += 0.04) {
    filter.update(ns(t), pressureAt(0.0) + step_pa);
  }
  EXPECT_EQ(filter.absorbedSteps(), 1);
  EXPECT_NEAR(filter.height(), 0.0, 1e-6);
  // A ride after the step is still measured from the corrected level.
  for (double h = 0.0; h < 3.0; h += 0.06, t += 0.04) {
    filter.update(ns(t), pressureAt(h) + step_pa);
  }
  for (double end = t + 5.0; t < end; t += 0.04) {
    filter.update(ns(t), pressureAt(3.0) + step_pa);
  }
  EXPECT_NEAR(filter.height(), 3.0, 0.05);
}

// A driver that stalls in a ride and stamps its old reading late: the height change of the stall
// arrives one normal interval later and is motion, not a pressure step.
TEST(BarometricHeight, AStallInARideIsNotAPressureStep)
{
  BarometricHeightFilter filter;
  double t = 0.0;
  for (; t < 5.0; t += 0.12) {
    ASSERT_TRUE(filter.update(ns(t), pressureAt(0.0)));
  }
  double h = 0.0;
  for (; h > -1.8; h -= 1.6 * 0.12, t += 0.12) {
    ASSERT_TRUE(filter.update(ns(t), pressureAt(h)));
  }
  t += 0.87;
  ASSERT_TRUE(filter.update(ns(t), pressureAt(h)));  // the old reading
  t += 0.12;
  EXPECT_TRUE(filter.update(ns(t), pressureAt(-3.6)));
  for (const double end = t + 5.0; t < end; ) {
    t += 0.12;
    ASSERT_TRUE(filter.update(ns(t), pressureAt(-3.6)));
  }
  EXPECT_NEAR(filter.height(), -3.6, 0.04);
  EXPECT_EQ(filter.absorbedSteps(), 0);
}

TEST(BarometricHeight, ReferenceStationCancelsTheWeather)
{
  BarometricHeightFilter with_reference;
  BarometricHeightFilter without;
  // The weather drops the pressure by 300 Pa (25 m!) over 10 min; the robot stays put.
  for (double t = 0.0; t <= 600.0; t += 0.5) {
    const double base = kSeaLevelPa - 0.5 * t;
    with_reference.update(ns(t), pressureAt(2.0, base), base);
    without.update(ns(t), pressureAt(2.0, base));
  }
  EXPECT_NEAR(with_reference.height(), 0.0, 1e-6);
  EXPECT_GT(without.height(), 20.0);
}

TEST(BarometricHeight, IgnoresInvalidAndOutOfOrderSamples)
{
  BarometricHeightFilter filter;
  double height = 0.0;
  EXPECT_FALSE(filter.heightAt(0, height));
  EXPECT_FALSE(filter.update(ns(0.0), 0.0));
  EXPECT_TRUE(filter.update(ns(1.0), pressureAt(0.0)));
  EXPECT_FALSE(filter.update(ns(0.5), pressureAt(0.0)));
  EXPECT_FALSE(filter.update(ns(1.0), pressureAt(0.0)));
  EXPECT_FALSE(filter.update(ns(2.0), pressureAt(0.0), kSeaLevelPa));  // reference appears
  EXPECT_TRUE(filter.heightAt(ns(1.5), height));
  EXPECT_FALSE(filter.heightAt(ns(3.0), height));
}

}  // namespace
