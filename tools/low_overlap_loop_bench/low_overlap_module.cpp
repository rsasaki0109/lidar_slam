// low_overlap_loop.hpp for whole.py, which asks it for one pair of places at a time. Build:
//   c++ -O3 -shared -fPIC -std=c++17 $(python -m pybind11 --includes) -I/usr/include/eigen3
//     -I../../core/include low_overlap_module.cpp -o low_overlap_module$(python-config --extension-suffix)

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <tuple>
#include <utility>
#include <vector>

#include "graph_based_slam/low_overlap_loop.hpp"

namespace rule = graphslam::low_overlap_loop;
using Points = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;
using Scans = std::vector<std::pair<Points, Eigen::Matrix4d>>;

static std::vector<rule::Scan> scansOf(const Scans & in)
{
  std::vector<rule::Scan> out(in.size());
  for (std::size_t k = 0; k < in.size(); ++k) {
    for (Eigen::Index i = 0; i < in[k].first.rows(); ++i) {
      out[k].points.push_back(in[k].first.row(i).transpose().cast<float>());
    }
    out[k].pose = Eigen::Isometry3d(in[k].second);
  }
  return out;
}

PYBIND11_MODULE(low_overlap_module, m)
{
  m.def(
    "close_loop", [](const Scans & source, const Scans & target, double travel_m,
    double min_explained, double min_information_ratio) {
      rule::Config config;
      config.min_explained = min_explained;
      config.min_information_ratio = min_information_ratio;
      const rule::Result r = rule::closeLoop(scansOf(source), scansOf(target), travel_m, config);
      return std::make_tuple(
        r.accepted(), Eigen::Matrix4d(r.correction.matrix()), r.score, r.rmse_m);
    });
}
