// Copyright 2026 lidarslam_ros2 contributors. BSD-2-Clause.
//
// lidarslam._core.OdometryDriver: the RKO-LIO offline pipeline (rko_lio::driver::OfflineDriver)
// with its parameters from a Python dict. The ROS 2 node reads the same parameter names, types and
// defaults through rko_lio::driver::declare_driver_config.

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "lidarslam_core/lidar_only_odometry.hpp"
#include "lidarslam_core/sensor_messages.hpp"
#include "rko_lio/driver/driver_config.hpp"
#include "rko_lio/driver/offline_driver.hpp"
#include "rko_lio/driver/parameters.hpp"

namespace py = pybind11;

namespace
{

// rko_lio::driver::Parameters over a Python dict {name: value}. Integers are accepted where the
// node reads a double; other type mismatches raise TypeError naming the parameter.
class DictParameters : public rko_lio::driver::Parameters
{
public:
  explicit DictParameters(py::dict values)
  : values_(std::move(values)) {}

  bool get_bool(const std::string & name, bool default_value) override
  {
    const auto value = lookup(name);
    if (!value) {return default_value;}
    if (!py::isinstance<py::bool_>(*value)) {throw type_error(name, "a bool");}
    return value->cast<bool>();
  }
  int64_t get_int(const std::string & name, int64_t default_value) override
  {
    const auto value = lookup(name);
    if (!value) {return default_value;}
    if (!py::isinstance<py::int_>(*value) || py::isinstance<py::bool_>(*value)) {
      throw type_error(name, "an integer");
    }
    return value->cast<int64_t>();
  }
  double get_double(const std::string & name, double default_value) override
  {
    const auto value = lookup(name);
    if (!value) {return default_value;}
    if (py::isinstance<py::bool_>(*value) ||
      !(py::isinstance<py::float_>(*value) || py::isinstance<py::int_>(*value)))
    {
      throw type_error(name, "a number");
    }
    return value->cast<double>();
  }
  std::string get_string(const std::string & name, const std::string & default_value) override
  {
    const auto value = lookup(name);
    if (!value) {return default_value;}
    if (!py::isinstance<py::str>(*value)) {throw type_error(name, "a string");}
    return value->cast<std::string>();
  }
  std::vector<double> get_double_array(
    const std::string & name, const std::vector<double> & default_value) override
  {
    const auto value = lookup(name);
    if (!value) {return default_value;}
    try {
      return value->cast<std::vector<double>>();
    } catch (const py::cast_error &) {
      throw type_error(name, "a list of numbers");
    }
  }
  std::vector<int64_t> get_int_array(
    const std::string & name, const std::vector<int64_t> & default_value) override
  {
    const auto value = lookup(name);
    if (!value) {return default_value;}
    try {
      return value->cast<std::vector<int64_t>>();
    } catch (const py::cast_error &) {
      throw type_error(name, "a list of integers");
    }
  }
  std::string get_required_string(const std::string & name) override
  {
    const auto value = lookup(name);
    if (!value) {throw py::key_error("required parameter '" + name + "' is not set");}
    if (!py::isinstance<py::str>(*value)) {throw type_error(name, "a string");}
    return value->cast<std::string>();
  }
  void info(const std::string & message) override {log("INFO", message);}
  void warn(const std::string & message) override {log("WARN", message);}

  // Names in the dict that the driver never read (typos, or parameters of other nodes).
  std::vector<std::string> unused() const
  {
    std::vector<std::string> names;
    for (const auto & item : values_) {
      const auto name = item.first.cast<std::string>();
      if (!read_.count(name)) {names.push_back(name);}
    }
    return names;
  }

  static void log(const char * level, const std::string & message)
  {
    std::cerr << "[rko_lio] [" << level << "] " << message << std::endl;
  }

private:
  std::optional<py::object> lookup(const std::string & name)
  {
    read_.insert(name);
    if (!values_.contains(name)) {return std::nullopt;}
    py::object value = values_[py::str(name)];
    if (value.is_none()) {return std::nullopt;}
    return value;
  }
  static py::type_error type_error(const std::string & name, const char * expected)
  {
    return py::type_error("parameter '" + name + "' must be " + expected);
  }

  py::dict values_;
  std::set<std::string> read_;
};

rko_lio::core::Nsec to_nsec(const lidarslam_core::Stamp & stamp)
{
  // rclcpp::Time(stamp).nanoseconds(), as the ROS 2 node converts header stamps.
  return rko_lio::core::Nsec(static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec);
}

rko_lio::driver::PointCloudView view_of(const lidarslam_core::PackedCloud & cloud)
{
  rko_lio::driver::PointCloudView view;
  view.height = cloud.height;
  view.width = cloud.width;
  view.point_step = cloud.point_step;
  view.fields.reserve(cloud.fields.size());
  for (const auto & field : cloud.fields) {
    view.fields.push_back({field.name, field.offset, field.datatype, field.count});
  }
  view.data = cloud.data.data();
  view.data_size = cloud.data.size();
  return view;
}

struct PoseRecord
{
  int64_t time_ns;
  std::array<double, 7> pose;  // x, y, z, qx, qy, qz, qw
};

class OdometryDriver
{
public:
  OdometryDriver(py::dict params, std::size_t max_lidar_buffer_size)
  {
    DictParameters parameters(params);
    const bool lidar_only = parameters.get_bool("lidar_only", false);
    const bool with_imu = parameters.get_bool("plane_odometry", false) && !lidar_only;
    auto config = rko_lio::driver::declare_driver_config(parameters);
    unused_ = parameters.unused();
    const auto output = [this](const rko_lio::driver::OdometryOutput & o) {on_output(o);};
    const auto info = [](const std::string & m) {DictParameters::log("INFO", m);};
    const auto warn = [](const std::string & m) {DictParameters::log("WARN", m);};
    if (lidar_only || with_imu) {
      with_imu_ = with_imu;
      lidar_only_ = std::make_unique<lidarslam_core::LidarOnlyDriver>(
        std::move(config), output, info, warn, with_imu);
    } else {
      driver_ = std::make_unique<rko_lio::driver::OfflineDriver>(
        std::move(config), output, info, warn, max_lidar_buffer_size);
    }
  }

  void add_imu(const lidarslam_core::ImuSample & imu)
  {
    if (lidar_only()) {
      throw std::logic_error("add_imu: the odometry runs without an IMU (lidar_only)");
    }
    const auto & a = imu.linear_acceleration;
    const auto & w = imu.angular_velocity;
    const Eigen::Vector3d acceleration(a[0], a[1], a[2]);
    const Eigen::Vector3d rate(w[0], w[1], w[2]);
    if (lidar_only_) {
      lidar_only_->add_imu(to_nsec(imu.header.stamp), acceleration, rate);
    } else {
      driver_->add_imu(to_nsec(imu.header.stamp), acceleration, rate);
    }
  }

  void add_lidar(const lidarslam_core::PackedCloud & cloud)
  {
    // The driver throws std::runtime_error when it cannot tell whether a scan's per-point times
    // are relative to its stamp or absolute. For the first scan that is a setting to correct.
    // Later it is an odd scan, such as one that lost its first packets, and must not end hours of
    // driving.
    try {
      if (lidar_only_) {
        lidar_only_->add_lidar(view_of(cloud), to_nsec(cloud.header.stamp));
      } else {
        driver_->add_lidar(view_of(cloud), to_nsec(cloud.header.stamp));
      }
    } catch (const std::runtime_error & error) {
      if (!lidar_accepted_ || ++refused_in_a_row_ >= kMaxRefusedInARow) {throw;}
      ++refused_lidar_frames_;
      DictParameters::log("WARN", std::string("Dropping a LiDAR scan: ") + error.what());
      return;
    }
    lidar_accepted_ = true;
    refused_in_a_row_ = 0;
  }

  std::size_t refused_lidar_frames() const {return refused_lidar_frames_;}

  py::list take_outputs()
  {
    py::list result;
    for (auto & output : outputs_) {
      py::dict item;
      item["time_ns"] = output.time_ns;
      item["pose"] = output.pose;
      item["velocity"] = output.velocity;
      item["angular_velocity"] = output.angular_velocity;
      item["pose_covariance"] = output.pose_covariance;
      item["twist_covariance"] = output.twist_covariance;
      item["sector_disagreement"] = output.sector_disagreement;
      item["rejected_sectors"] = output.rejected_sectors;
      if (!output.scan.empty()) {
        // The array takes the points over instead of copying them.
        using Points = decltype(output.scan);
        static_assert(sizeof(Points::value_type) == 3 * sizeof(double));
        auto points = std::make_unique<Points>(std::move(output.scan));
        const py::ssize_t count = static_cast<py::ssize_t>(points->size());
        double * first = points->front().data();
        const py::capsule owner(points.get(), [](void * p) {delete static_cast<Points *>(p);});
        points.release();
        py::array_t<double> scan({count, py::ssize_t{3}}, first, owner);
        item["deskewed_scan"] = scan;
      }
      result.append(item);
    }
    outputs_.clear();
    return result;
  }

  void write_tum(const std::string & path) const {driver().write_tum(path);}
  void stream_tum(const std::string & path, std::size_t block) {driver().stream_tum(path, block);}
  std::size_t pending_lidar_frames() const
  {
    return driver().pending_lidar_frames() + (lidar_only_ ? lidar_only_->waiting_scans() : 0);
  }
  std::vector<std::string> unused_parameters() const {return unused_;}
  std::string lidar_topic() const {return driver().config().lidar_topic;}
  bool lidar_only() const {return lidar_only_ != nullptr && !with_imu_;}
  std::size_t predicted_scans() const {return lidar_only_ ? lidar_only_->predicted_scans() : 0;}
  std::string imu_topic() const {return driver().config().imu_topic;}

private:
  struct Output
  {
    int64_t time_ns;
    std::array<double, 7> pose;
    std::array<double, 3> velocity;
    std::array<double, 3> angular_velocity;
    std::array<double, 36> pose_covariance;
    std::array<double, 36> twist_covariance;
    double sector_disagreement;
    unsigned rejected_sectors;
    rko_lio::core::Vector3dVector scan;
  };

  void on_output(const rko_lio::driver::OdometryOutput & output)
  {
    const auto & t = output.pose.translation();
    const auto & q = output.pose.unit_quaternion();
    outputs_.push_back(Output{
        output.time.count(),
        {t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w()},
        {output.velocity.x(), output.velocity.y(), output.velocity.z()},
        {output.angular_velocity.x(), output.angular_velocity.y(), output.angular_velocity.z()},
        output.pose_covariance,
        output.twist_covariance,
        output.sector_disagreement,
        output.rejected_sectors,
        output.deskewed_scan});
  }

  rko_lio::driver::OfflineDriver & driver() const
  {
    return lidar_only_ ? lidar_only_->driver() : *driver_;
  }

  std::unique_ptr<rko_lio::driver::OfflineDriver> driver_;
  std::unique_ptr<lidarslam_core::LidarOnlyDriver> lidar_only_;  // in place of driver_
  bool with_imu_ = false;  // plane_odometry: lidar_only_ with the IMU

  // As many in a row are no odd scans: about a second of a 10 Hz LiDAR.
  static constexpr int kMaxRefusedInARow = 10;

  bool lidar_accepted_ = false;
  int refused_in_a_row_ = 0;
  std::size_t refused_lidar_frames_ = 0;
  std::vector<Output> outputs_;
  std::vector<std::string> unused_;
};

}  // namespace

void bind_frontend(py::module_ & m)
{
  py::class_<OdometryDriver>(m, "OdometryDriver",
    "RKO-LIO offline odometry. `params` uses the ROS 2 node's parameter names "
    "(imu_topic, lidar_topic, base_frame, extrinsic_*2base_quat_xyzw_xyz, voxel_size, ...); "
    "`lidar_only` runs without an IMU: do not call add_imu then.")
  .def(py::init<py::dict, std::size_t>(), py::arg("params"), py::arg("max_lidar_buffer_size") = 10)
  .def("add_imu", &OdometryDriver::add_imu, py::arg("imu"))
  .def("add_lidar", &OdometryDriver::add_lidar, py::arg("cloud"))
  .def("take_outputs", &OdometryDriver::take_outputs,
    "Odometry produced since the last call: dicts with time_ns, pose [x y z qx qy qz qw], "
    "velocity, angular_velocity, pose_covariance, twist_covariance (with "
    "point_to_plane_diagnostics twist_covariance_scale times its inverse Hessian, otherwise "
    "fixed: twist_stddev_linear, twist_stddev_angular), sector_disagreement (NaN unless "
    "point_to_plane_diagnostics is on), rejected_sectors (bit s: sector s left out by "
    "sector_reject_disagreement) and, with publish_deskewed_scan, deskewed_scan.")
  .def("write_tum", &OdometryDriver::write_tum, py::arg("path"),
    "The trajectory file the ROS 2 node writes with dump_results (6 decimals).")
  .def("stream_tum", &OdometryDriver::stream_tum, py::arg("path"), py::arg("block") = 1024,
    "Write that file while the log runs, `block` poses at a time, and drop the written "
    "poses from memory. Call it before the first frame, and write_tum() at the end: the file is the "
    "same. Poses that cannot be written stay in memory.")
  .def_property_readonly("pending_lidar_frames", &OdometryDriver::pending_lidar_frames)
  .def_property_readonly(
    "refused_lidar_frames", &OdometryDriver::refused_lidar_frames,
    "Scans dropped because their per-point times could not be placed.")
  .def_property_readonly("unused_parameters", &OdometryDriver::unused_parameters)
  .def_property_readonly("lidar_only", &OdometryDriver::lidar_only)
  .def_property_readonly("predicted_scans", &OdometryDriver::predicted_scans,
    "With lidar_only: scans whose motion could not be estimated from the points.")
  .def_property_readonly("lidar_topic", &OdometryDriver::lidar_topic)
  .def_property_readonly("imu_topic", &OdometryDriver::imu_topic);
}
