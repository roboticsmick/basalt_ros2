/**
BSD 3-Clause License

This file is part of the Basalt project.
https://gitlab.com/VladyslavUsenko/basalt.git

Copyright (c) 2019, Vladyslav Usenko and Nikolaus Demmel.
All rights reserved.
*/
#pragma once

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include <yaml-cpp/yaml.h>

#include <basalt/calibration/calibration.hpp>
#include <basalt/camera/generic_camera.hpp>
#include <basalt/utils/assert.h>

namespace basalt {

/// @brief Names of the intrinsic parameters of a camera model, in Basalt's
/// parameter order and spelled as in calibration.json.
/// @param camera_type model name, as GenericCamera::getName() gives it.
/// @return the names; empty for a model GenericCamera cannot hold.
inline const std::vector<std::string>& cameraParamNames(
    const std::string& camera_type) {
  static const std::vector<std::pair<std::string, std::vector<std::string>>>
      table = {
          {"pinhole", {"fx", "fy", "cx", "cy"}},
          {"pinhole-radtan8",
           {"fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3", "k4", "k5",
            "k6"}},
          {"kb4", {"fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"}},
          {"ds", {"fx", "fy", "cx", "cy", "xi", "alpha"}},
          {"eucm", {"fx", "fy", "cx", "cy", "alpha", "beta"}},
          {"ucm", {"fx", "fy", "cx", "cy", "alpha"}}};
  static const std::vector<std::string> none;
  for (const auto& entry : table) {
    if (entry.first == camera_type) return entry.second;
  }
  return none;
}

namespace calib_yaml_detail {

/// @brief Emit T_imu_cam: one pose per camera.
inline void emitPoses(YAML::Emitter& out, const Calibration<double>& calib) {
  out << YAML::Comment(
      "Pose of each camera in the IMU frame: maps a point from camera to IMU\n"
      "coordinates. px/py/pz in metres, rotation as quaternion qx/qy/qz/qw");
  out << YAML::Key << "T_imu_cam" << YAML::Value << YAML::BeginSeq;
  for (const auto& T : calib.T_i_c) {
    const Eigen::Vector3d& t = T.translation();
    const Eigen::Quaterniond q = T.unit_quaternion();
    out << YAML::BeginMap;
    out << YAML::Key << "px" << YAML::Value << t.x();
    out << YAML::Key << "py" << YAML::Value << t.y();
    out << YAML::Key << "pz" << YAML::Value << t.z();
    out << YAML::Key << "qx" << YAML::Value << q.x();
    out << YAML::Key << "qy" << YAML::Value << q.y();
    out << YAML::Key << "qz" << YAML::Value << q.z();
    out << YAML::Key << "qw" << YAML::Value << q.w();
    out << YAML::EndMap;
  }
  out << YAML::EndSeq;
}

/// @brief Emit intrinsics and resolution.
/// @throws std::runtime_error for a model cameraParamNames does not know.
inline void emitCameras(YAML::Emitter& out, const Calibration<double>& calib) {
  out << YAML::Newline;
  out << YAML::Comment(
      "Camera intrinsics, one per camera, in the order of T_imu_cam.\n"
      "pinhole-radtan8: rpmax is the radius of the area where the lens model\n"
      "is valid; 0 means everywhere");
  out << YAML::Key << "intrinsics" << YAML::Value << YAML::BeginSeq;
  for (const auto& cam : calib.intrinsics) {
    const std::string type = cam.getName();
    const auto& names = cameraParamNames(type);
    const auto params = cam.getParam();
    if (names.size() != static_cast<size_t>(params.size())) {
      throw std::runtime_error("calibration.yaml: no parameter names for " +
                               type + " with " +
                               std::to_string(params.size()) + " parameters");
    }
    out << YAML::BeginMap;
    out << YAML::Key << "camera_type" << YAML::Value << type;
    out << YAML::Key << "intrinsics" << YAML::Value << YAML::BeginMap;
    for (size_t i = 0; i < names.size(); i++) {
      out << YAML::Key << names[i] << YAML::Value << params[i];
    }
    const auto* radtan8 =
        std::get_if<PinholeRadtan8Camera<double>>(&cam.variant);
    if (radtan8 != nullptr) {
      out << YAML::Key << "rpmax" << YAML::Value << radtan8->getRpmax();
    }
    out << YAML::EndMap << YAML::EndMap;
  }
  out << YAML::EndSeq;

  out << YAML::Newline;
  out << YAML::Comment("Image size [width, height] of each camera, in pixels");
  out << YAML::Key << "resolution" << YAML::Value << YAML::BeginSeq;
  for (const auto& res : calib.resolution) {
    out << YAML::Flow << YAML::BeginSeq << res.x() << res.y() << YAML::EndSeq;
  }
  out << YAML::EndSeq;
}

/// @brief Emit one key holding a flow sequence of a vector's values.
template <class Vec>
void emitFlow(YAML::Emitter& out, const char* key, const Vec& v) {
  out << YAML::Key << key << YAML::Value << YAML::Flow << YAML::BeginSeq;
  for (int i = 0; i < v.size(); ++i) out << v[i];
  out << YAML::EndSeq;
}

/// @brief Emit the IMU fields and cam_time_offset_ns.
inline void emitImu(YAML::Emitter& out, const Calibration<double>& calib) {
  out << YAML::Newline << YAML::Comment("IMU sampling rate, Hz");
  out << YAML::Key << "imu_update_rate" << YAML::Value << calib.imu_update_rate;
  out << YAML::Newline;
  out << YAML::Comment(
      "Accelerometer calibration, 9 values: bias x y z, then the lower\n"
      "triangle of the scale and axis-alignment matrix");
  emitFlow(out, "calib_accel_bias", calib.calib_accel_bias.getParam());
  out << YAML::Newline;
  out << YAML::Comment(
      "Gyroscope calibration, 12 values: bias x y z, then the 3x3 scale and\n"
      "axis-alignment matrix, column by column");
  emitFlow(out, "calib_gyro_bias", calib.calib_gyro_bias.getParam());
  out << YAML::Newline;
  out << YAML::Comment(
      "IMU noise densities and bias random walks, continuous time, x y z");
  emitFlow(out, "accel_noise_std", calib.accel_noise_std);
  emitFlow(out, "gyro_noise_std", calib.gyro_noise_std);
  emitFlow(out, "accel_bias_std", calib.accel_bias_std);
  emitFlow(out, "gyro_bias_std", calib.gyro_bias_std);
  out << YAML::Newline;
  out << YAML::Comment(
      "Camera-IMU time offset, ns: added to each image timestamp to put it on\n"
      "the IMU clock");
  out << YAML::Key << "cam_time_offset_ns" << YAML::Value
      << calib.cam_time_offset_ns;
}

/// @brief Emit the vignette in the layout cereal gives it in the JSON.
inline void emitVignette(YAML::Emitter& out,
                         const Calibration<double>& calib) {
  out << YAML::Newline;
  out << YAML::Comment(
      "Vignetting, one spline per camera, from compute_vign; empty if not\n"
      "run. Same layout as calibration.json: value0 is the start, value1 the\n"
      "knot spacing (both in the spline's units), value2 the knots, one value\n"
      "each. Not used by the VIO node");
  out << YAML::Key << "vignette" << YAML::Value << YAML::BeginSeq;
  for (const auto& spline : calib.vignette) {
    out << YAML::BeginMap;
    out << YAML::Key << "value0" << YAML::Value << spline.minTimeNs();
    out << YAML::Key << "value1" << YAML::Value << spline.getTimeIntervalNs();
    out << YAML::Key << "value2" << YAML::Value << YAML::Flow << YAML::BeginSeq;
    for (const auto& knot : spline.getKnots()) {
      out << YAML::BeginSeq << knot[0] << YAML::EndSeq;
    }
    out << YAML::EndSeq << YAML::EndMap;
  }
  out << YAML::EndSeq;
}

}  // namespace calib_yaml_detail

/// @brief Text of calibration.yaml: the same keys and values as
/// calibration.json, with comments. calibFromYaml reads it back.
/// @param calib calibration to write.
/// @return the YAML text, ending in a newline.
/// @throws std::runtime_error for a camera model with no parameter names.
inline std::string calibToYaml(const Calibration<double>& calib) {
  YAML::Emitter out;
  out.SetDoublePrecision(17);  // round-trip safe double precision
  out << YAML::Comment(
      "basalt calibration, written by basalt_calibrate / basalt_calibrate_imu\n"
      "Holds the same values as calibration.json beside it.\n"
      "Load with: ros2 run basalt_ros2 visual_odometry_node "
      "--ros-args -p calib_path:=<this file>");
  out << YAML::Newline << YAML::BeginMap;
  calib_yaml_detail::emitPoses(out, calib);
  calib_yaml_detail::emitCameras(out, calib);
  calib_yaml_detail::emitImu(out, calib);
  calib_yaml_detail::emitVignette(out, calib);
  out << YAML::EndMap;
  return std::string(out.c_str()) + "\n";
}

/// @brief One camera from its calibration.yaml entry.
/// @param node entry with camera_type and an intrinsics map.
/// @return the camera.
/// @throws std::runtime_error for an unknown model; YAML::Exception for a
/// missing parameter.
inline GenericCamera<double> cameraFromYaml(const YAML::Node& node) {
  const std::string type = node["camera_type"].as<std::string>();
  const auto& names = cameraParamNames(type);
  GenericCamera<double> cam = GenericCamera<double>::fromString(type);
  // WHY: fromString leaves the first model of the variant for a name it does
  // not know, so if cameraParamNames ever lists a model the variant lacks,
  // that camera would load as eucm without a word.
  if (names.empty() || cam.getName() != type) {
    throw std::runtime_error("unsupported camera type: " + type);
  }
  const YAML::Node intr = node["intrinsics"];
  std::visit(
      [&](auto& model) {
        using Model = std::decay_t<decltype(model)>;
        typename Model::VecN p;
        BASALT_ASSERT(static_cast<size_t>(p.size()) == names.size());
        for (size_t i = 0; i < names.size(); i++) {
          p[i] = intr[names[i]].template as<double>();
        }
        if constexpr (std::is_same_v<Model, PinholeRadtan8Camera<double>>) {
          // WHY: without rpmax the constructor computes its own, so the YAML
          // loaded a different valid image area than the JSON, which stores it.
          // -1 keeps that computation for files written before rpmax was.
          const double rpmax =
              intr["rpmax"] ? intr["rpmax"].template as<double>() : -1.0;
          model = Model(p, rpmax);
        } else {
          model = Model(p);
        }
      },
      cam.variant);
  return cam;
}

namespace calib_yaml_detail {

/// Quaternion norm error up to which the stored values are kept bit for bit.
inline constexpr double QUAT_EXACT_TOL = 1e-9;
/// Norm error up to which a quaternion is normalised with a warning, as a
/// hand-typed 0.7071 is; beyond it the pose is refused.
inline constexpr double QUAT_FIX_TOL = 1e-3;

/// @brief One T_imu_cam pose.
/// @throws std::runtime_error for a non-finite value or a quaternion further
/// than QUAT_FIX_TOL from unit length.
inline Sophus::SE3d poseFromYaml(const YAML::Node& tf,
                                 std::vector<std::string>& warnings) {
  const Eigen::Vector3d t(tf["px"].as<double>(), tf["py"].as<double>(),
                          tf["pz"].as<double>());
  Eigen::Vector4d q(tf["qx"].as<double>(), tf["qy"].as<double>(),
                    tf["qz"].as<double>(), tf["qw"].as<double>());
  const double err = std::abs(q.norm() - 1.0);
  // WHY: written as !(err <= tol) so that NaN, which fails every comparison,
  // is refused too.
  if (!t.allFinite() || !(err <= QUAT_FIX_TOL)) {
    throw std::runtime_error(
        "T_imu_cam: a value is not finite or the quaternion is not unit "
        "length");
  }
  // WHY: the JSON loader copies the quaternion as stored. Normalising every
  // one moved the last bit, so the two files loaded different poses.
  if (err > QUAT_EXACT_TOL) {
    q.normalize();
    warnings.push_back("T_imu_cam quaternion normalised, it was " +
                       std::to_string(err) + " from unit length");
  }
  Sophus::SE3d T;
  T.translation() = t;
  for (int i = 0; i < 4; i++) T.so3().data()[i] = q[i];
  return T;
}

/// @brief Read the IMU fields and cam_time_offset_ns, warning for each one
/// that is missing.
inline void loadImu(const YAML::Node& root, Calibration<double>& calib,
                    std::vector<std::string>& warnings) {
  if (root["imu_update_rate"]) {
    calib.imu_update_rate = root["imu_update_rate"].as<double>();
  } else {
    warnings.push_back(
        "imu_update_rate missing, using " +
        std::to_string(calib.imu_update_rate) +
        " Hz. It scales the IMU noise weighting (sigma_d = sigma_c * "
        "sqrt(rate)).");
  }
  const auto load_vec = [&](const char* key, auto& v, const char* missing) {
    const YAML::Node n = root[key];
    if (n && n.IsSequence() && n.size() == static_cast<size_t>(v.size())) {
      for (int i = 0; i < v.size(); ++i) v[i] = n[i].as<double>();
    } else {
      warnings.push_back(std::string(key) + " missing or wrong size, " +
                         missing);
    }
  };
  const char* deflt = "using the default";
  load_vec("accel_noise_std", calib.accel_noise_std, deflt);
  load_vec("gyro_noise_std", calib.gyro_noise_std, deflt);
  load_vec("accel_bias_std", calib.accel_bias_std, deflt);
  load_vec("gyro_bias_std", calib.gyro_bias_std, deflt);
  load_vec("calib_accel_bias", calib.calib_accel_bias.getParam(),
           "using zero; VIO estimates accelerometer bias online from scratch");
  load_vec("calib_gyro_bias", calib.calib_gyro_bias.getParam(),
           "using zero; VIO estimates gyroscope bias online from scratch");
  if (root["cam_time_offset_ns"]) {
    calib.cam_time_offset_ns = root["cam_time_offset_ns"].as<int64_t>();
  } else {
    warnings.push_back("cam_time_offset_ns missing, using 0");
  }
}

/// @brief Read the vignette, in the layout emitVignette writes.
inline void loadVignette(const YAML::Node& root, Calibration<double>& calib) {
  if (!root["vignette"]) return;
  for (const auto& v : root["vignette"]) {
    RdSpline<1, 4, double> spline(v["value1"].as<int64_t>(),
                                  v["value0"].as<int64_t>());
    for (const auto& k : v["value2"]) {
      spline.knotsPushBack(Eigen::Matrix<double, 1, 1>(k[0].as<double>()));
    }
    calib.vignette.push_back(spline);
  }
}

}  // namespace calib_yaml_detail

/// @brief Read a calibration from a parsed calibration.yaml, as calibToYaml
/// writes it.
/// @param root parsed YAML document.
/// @param[out] warnings one line per optional field that was missing and
/// left at its default, and per quaternion that was normalised.
/// @return the calibration.
/// @throws std::runtime_error when T_imu_cam or intrinsics is missing, their
/// counts differ, a pose is invalid, or a camera model is unknown.
inline Calibration<double> calibFromYaml(const YAML::Node& root,
                                         std::vector<std::string>& warnings) {
  Calibration<double> calib;
  if (!root["T_imu_cam"] || !root["intrinsics"]) {
    throw std::runtime_error("needs T_imu_cam and intrinsics");
  }
  for (const auto& tf : root["T_imu_cam"]) {
    calib.T_i_c.push_back(calib_yaml_detail::poseFromYaml(tf, warnings));
  }
  for (const auto& cam : root["intrinsics"]) {
    calib.intrinsics.push_back(cameraFromYaml(cam));
  }
  if (calib.intrinsics.size() != calib.T_i_c.size()) {
    throw std::runtime_error("T_imu_cam and intrinsics differ in length");
  }
  if (root["resolution"]) {
    for (const auto& res : root["resolution"]) {
      calib.resolution.emplace_back(res[0].as<int>(), res[1].as<int>());
    }
  } else {
    warnings.push_back("resolution missing: no image size per camera");
  }
  calib_yaml_detail::loadImu(root, calib, warnings);
  calib_yaml_detail::loadVignette(root, calib);
  return calib;
}

/// @brief Read calibration.yaml from a file.
/// @param path file to read.
/// @param[out] warnings see calibFromYaml.
/// @return the calibration.
/// @throws std::runtime_error naming the file for any read or format error.
inline Calibration<double> loadCalibrationYaml(
    const std::string& path, std::vector<std::string>& warnings) {
  try {
    return calibFromYaml(YAML::LoadFile(path), warnings);
  } catch (const std::exception& e) {
    throw std::runtime_error(path + ": " + e.what());
  }
}

}  // namespace basalt
