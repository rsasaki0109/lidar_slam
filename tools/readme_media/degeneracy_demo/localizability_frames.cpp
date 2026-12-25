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

// Runs the backend's eigenvalue-based degeneracy detector frame by frame for the renderers next to
// this file: per-direction classification (localizability_analysis.hpp) and the persistent
// weak-axis gate (persistent_weak_direction.hpp), exactly as the library defines them.
//
// Default (render_degeneracy_eigen_demo.py): H is the point-to-plane Gauss-Newton Hessian
// (synthetic_degeneracy_fixtures.hpp).
//   stdin:  "frame px py pz nx ny nz offset" per correspondence (sensor frame)
// --covariance (render_degeneracy_real_demo.py): H is the inverse of RKO-LIO's odometry pose
// covariance, as the backend reads it (odometry_covariance_localizability.hpp). A scan without ICP
// diagnostics resets the gate, as the backend does.
//   stdin:  "frame c0 ... c35" per scan (row-major [x y z rx ry rz] covariance)
// stdout: one CSV row per frame (header first). In --covariance mode `points` is 1 when the scan
// had diagnostics, else 0.
// Both modes end each row with the translation-only observability (analyzeTranslationObservability):
// t_valid, t_ratio (weakest translation information / trace(H_tt)), t_weak, t_dir0..2.

#include <array>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "graph_based_slam/localizability_analysis.hpp"
#include "graph_based_slam/odometry_covariance_localizability.hpp"
#include "graph_based_slam/persistent_weak_direction.hpp"
#include "graph_based_slam/synthetic_degeneracy_fixtures.hpp"

namespace dg = graphslam::degeneracy;

namespace
{

void printHeader()
{
  std::cout << "frame,points";
  for (int i = 0; i < 6; ++i) {
    std::cout << ",lambda" << i << ",contrib" << i << ",category" << i;
    for (int k = 0; k < 6; ++k) {
      std::cout << ",v" << i << "_" << k;
    }
  }
  std::cout << ",condition_number,consecutive,confirmed"
            << ",t_valid,t_ratio,t_weak,t_dir0,t_dir1,t_dir2\n";
  std::cout << std::setprecision(10);
}

void printRow(
  int frame, size_t points, const dg::LocalizabilityReport & report,
  const dg::PersistentWeakDirectionState & state, const dg::TranslationObservability & translation)
{
  std::cout << frame << ',' << points;
  for (const auto & direction : report.directions) {
    std::cout << ',' << direction.eigenvalue << ',' << direction.normalized_contribution << ','
              << static_cast<int>(direction.category);
    for (int k = 0; k < 6; ++k) {
      std::cout << ',' << direction.eigenvector(k);
    }
  }
  std::cout << ',' << report.condition_number << ',' << state.consecutive_scans << ','
            << (state.confirmed ? 1 : 0) << ',' << (translation.valid ? 1 : 0) << ','
            << translation.weakest_ratio << ',' << (translation.weak ? 1 : 0);
  for (int k = 0; k < 3; ++k) {
    std::cout << ',' << translation.weakest_direction(k);
  }
  std::cout << '\n';
}

int runCovariance()
{
  dg::PersistentWeakDirectionTracker tracker;
  printHeader();
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream in(line);
    int frame = 0;
    std::array<double, 36> covariance{};
    if (!(in >> frame)) {
      continue;
    }
    bool complete = true;
    for (double & value : covariance) {
      complete = complete && static_cast<bool>(in >> value);
    }
    if (!complete) {
      continue;
    }
    const dg::CovarianceLocalizabilityResult result = dg::analyzeOdometryCovariance(covariance);
    if (!result.diagnostics_available) {
      tracker.reset();
    }
    const dg::PersistentWeakDirectionState state =
      result.diagnostics_available ? tracker.observe(result.report) : tracker.state();
    printRow(
      frame, result.diagnostics_available ? 1 : 0, result.report, state, result.translation);
  }
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc > 1 && std::string(argv[1]) == "--covariance") {
    return runCovariance();
  }
  std::map<int, std::vector<dg::PlaneCorrespondence>> frames;
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream in(line);
    int frame = 0;
    dg::PlaneCorrespondence c;
    if (!(in >> frame >> c.point.x() >> c.point.y() >> c.point.z() >> c.normal.x() >>
      c.normal.y() >> c.normal.z() >> c.planar_offset))
    {
      continue;
    }
    frames[frame].push_back(c);
  }

  dg::PersistentWeakDirectionTracker tracker;
  printHeader();
  for (const auto & entry : frames) {
    const dg::GaussNewtonSystem system = dg::buildGaussNewtonSystem(entry.second);
    const dg::LocalizabilityReport report = dg::analyzeLocalizability(system.h, system.b);
    printRow(
      entry.first, system.residual_count, report, tracker.observe(report),
      dg::analyzeTranslationObservability(system.h));
  }
  return 0;
}
