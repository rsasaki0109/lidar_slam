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

// Runs the backend's eigenvalue-based degeneracy detector frame by frame for
// render_degeneracy_eigen_demo.py (next to this file): point-to-plane Gauss-Newton H
// (synthetic_degeneracy_fixtures.hpp), per-direction classification
// (localizability_analysis.hpp) and the persistent weak-axis gate
// (persistent_weak_direction.hpp), exactly as the library defines them.
//
// stdin:  "frame px py pz nx ny nz offset" per correspondence (sensor frame)
// stdout: one CSV row per frame (header first)

#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "graph_based_slam/localizability_analysis.hpp"
#include "graph_based_slam/persistent_weak_direction.hpp"
#include "graph_based_slam/synthetic_degeneracy_fixtures.hpp"

namespace dg = graphslam::degeneracy;

int main()
{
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
  std::cout << "frame,points";
  for (int i = 0; i < 6; ++i) {
    std::cout << ",lambda" << i << ",contrib" << i << ",category" << i;
    for (int k = 0; k < 6; ++k) {
      std::cout << ",v" << i << "_" << k;
    }
  }
  std::cout << ",condition_number,consecutive,confirmed\n";
  std::cout << std::setprecision(10);
  for (const auto & entry : frames) {
    const dg::GaussNewtonSystem system = dg::buildGaussNewtonSystem(entry.second);
    const dg::LocalizabilityReport report = dg::analyzeLocalizability(system.h, system.b);
    const dg::PersistentWeakDirectionState state = tracker.observe(report);
    std::cout << entry.first << ',' << system.residual_count;
    for (const auto & direction : report.directions) {
      std::cout << ',' << direction.eigenvalue << ',' << direction.normalized_contribution << ','
                << static_cast<int>(direction.category);
      for (int k = 0; k < 6; ++k) {
        std::cout << ',' << direction.eigenvector(k);
      }
    }
    std::cout << ',' << report.condition_number << ',' << state.consecutive_scans << ','
              << (state.confirmed ? 1 : 0) << '\n';
  }
  return 0;
}
