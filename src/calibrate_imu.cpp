/**
BSD 3-Clause License

This file is part of the Basalt project.
https://gitlab.com/VladyslavUsenko/basalt.git

Copyright (c) 2019, Vladyslav Usenko and Nikolaus Demmel.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#include <algorithm>
#include <filesystem>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include <basalt/optimization/spline_optimize.h>

#include <basalt/calibration/cam_imu_calib.h>
#include <basalt/calibration/calib_app.h>
#include <basalt/calibration/calib_server.h>

#include <CLI/CLI.hpp>

/// @brief Check the IMU noise values and the scripted button names.
/// @param noise accel noise, gyro noise, accel bias and gyro bias std.
/// @param gui_press button names given to --gui-press.
/// @param time_offset_asked whether --opt-cam-time-offset was given.
/// @return false, after an error message, when a value cannot be used.
static bool optionsAreValid(const std::vector<double> &noise,
                            const std::vector<std::string> &gui_press,
                            bool time_offset_asked) {
  for (const double v : noise) {
    // WHY: CLI11 parses "nan" and "inf". Zero and inf switch the IMU terms
    // off or make them infinite without a word, and a NaN weight gets a
    // step accepted, so each gave a calibration that looked finished.
    if (!std::isfinite(v) || v <= 0) {
      std::cerr << "ERROR: the IMU noise and bias std values must be finite "
                   "and above 0"
                << std::endl;
      return false;
    }
  }
  const std::vector<std::string> &names = basalt::CamImuCalib::buttonNames();
  for (const std::string &name : gui_press) {
    if (std::find(names.begin(), names.end(), name) == names.end()) {
      std::cerr << "ERROR: --gui-press: unknown button '" << name << "'"
                << std::endl;
      return false;
    }
  }
  const bool solves =
      std::find(gui_press.begin(), gui_press.end(), "optimize") !=
          gui_press.end() ||
      std::find(gui_press.begin(), gui_press.end(), "run_all") !=
          gui_press.end();
  if (time_offset_asked && !solves) {
    std::cerr << "ERROR: --opt-cam-time-offset needs optimize or run_all in "
                 "--gui-press; the app frees the offset by itself"
              << std::endl;
    return false;
  }
  return true;
}

/// @brief Register --cam-topics and the options that script the GUI.
/// @param app the command line parser to add the options to.
/// @param[out] cam_topics target of --cam-topics.
/// @param[out] gui_press target of --gui-press.
/// @param[out] gui_quit target of --gui-quit.
/// @param[out] opt_cam_time_offset target of --opt-cam-time-offset.
/// @param[out] opt_intr target of --opt-intr.
static void addScriptOptions(CLI::App &app,
                             std::vector<std::string> &cam_topics,
                             std::vector<std::string> &gui_press,
                             bool &gui_quit, bool &opt_cam_time_offset,
                             bool &opt_intr) {
  app.add_option("--cam-topics", cam_topics,
                 "ROS 2 bag only: image topics to use, camera ids in this "
                 "order; give the list the camera calibration was made with "
                 "(default: every image topic, alphabetical).");
  app.add_option("--gui-press", gui_press,
                 "Press these buttons in order at start, for example "
                 "--gui-press load_dataset detect_corners. optimize runs "
                 "until converged. run_all does every step of the guide in "
                 "order and saves only a converged result.");
  app.add_flag("--gui-quit", gui_quit,
               "Exit after --gui-press instead of opening the app; no "
               "window opens, so no display is needed. The presses stop at "
               "the first that fails: exit 1 if a button failed, 2 if "
               "optimize did not converge, else 0.");
  app.add_flag("--opt-cam-time-offset,!--no-opt-cam-time-offset",
               opt_cam_time_offset,
               "Whether the optimize of --gui-press also estimates the "
               "camera-IMU time offset, on by default: it solves with the "
               "offset fixed until converged, then again with it free. The "
               "app always does both.");
  app.add_flag("--opt-intr", opt_intr,
               "Start with opt_intr on, so optimize also changes the "
               "camera intrinsics. Not advised. Switched off again, with a "
               "warning, when the camera result has four distortion terms.");
}

/// @brief Check that the options a run reads were all given, or, for the
/// browser app, none of them.
/// @param app the parsed command line.
/// @param names the options a run needs.
/// @param app_mode true when the browser app starts, which can start empty.
/// @return false, after an error naming the missing ones, when only some were
/// given, or none without the app.
static bool runOptionsGiven(const CLI::App &app,
                            const std::vector<std::string> &names,
                            bool app_mode) {
  std::string missing;
  size_t given = 0;
  for (const std::string &name : names) {
    if (app.count(name) == 0) {
      missing += " " + name;
    } else {
      ++given;
    }
  }
  if (missing.empty()) return true;
  // Nothing given: the app opens on "Open recording".
  if (app_mode && given == 0) return true;
  std::cerr << "ERROR: missing" << missing
            << (app_mode ? " (give all of them, or none to choose them in "
                           "the app)"
                         : "")
            << std::endl;
  return false;
}

int main(int argc, char **argv) {
  std::string dataset_path;
  std::string dataset_type;
  std::string aprilgrid_path;
  std::string result_path;
  std::string cache_dataset_name = "calib-cam-imu";
  int skip_images = 1;
  std::string output_format = "json";
  std::vector<std::string> cam_topics;
  std::string imu_topic;
  std::vector<std::string> gui_press;
  bool gui_quit = false;
  bool opt_cam_time_offset = true;
  bool opt_intr = false;

  double accel_noise_std = 0.02;
  double gyro_noise_std = 0.0005;
  double accel_bias_std = 0.001;
  double gyro_bias_std = 0.0001;

  CLI::App app{"Calibrate IMU"};

  app.add_option("--dataset-path", dataset_path, "Path to dataset");
  app.add_option("--result-path", result_path, "Path to result folder");
  app.add_option("--dataset-type", dataset_type,
                 "Dataset type: euroc, bag (ROS1), bag2/mcap/db3 (ROS2), uzh, kitti");

  app.add_option("--aprilgrid", aprilgrid_path,
                 "Path to Aprilgrid config file)");

  app.add_option("--gyro-noise-std", gyro_noise_std, "Gyroscope noise std");
  app.add_option("--accel-noise-std", accel_noise_std,
                 "Accelerometer noise std");

  app.add_option("--gyro-bias-std", gyro_bias_std,
                 "Gyroscope bias random walk std");
  app.add_option("--accel-bias-std", accel_bias_std,
                 "Accelerometer bias random walk std");

  app.add_option("--cache-name", cache_dataset_name,
                 "Name to save cached files");

  app.add_option("--skip-images", skip_images, "Number of images to skip");
  app.add_option("--output-format", output_format,
                 "Output format: json (default) or yaml. "
                 "yaml also writes calibration.yaml beside calibration.json, with "
                 "the same keys and values, with comments.");

  addScriptOptions(app, cam_topics, gui_press, gui_quit, opt_cam_time_offset,
                   opt_intr);
  bool opt_imu_scale = false;
  app.add_flag("--opt-imu-scale", opt_imu_scale,
               "With --gui-press: the second solve of optimize also estimates "
               "the accelerometer and gyro scale and misalignment. Off by "
               "default, which suits an IMU calibrated at the factory. The "
               "app and basalt_calibrate --with-imu never solve them.");
  app.add_option("--imu-topic", imu_topic,
                 "ROS 2 bag only: the IMU topic to use (default: the first "
                 "IMU topic of the bag that is not under /fcu).");
  bool no_browser = false;
  app.add_flag("--no-browser", no_browser,
               "Start the browser app without opening a browser; open the "
               "printed address yourself, for example over SSH.");

  try {
    app.parse(argc, argv);
  } catch (const CLI::ParseError &e) {
    return app.exit(e);
  }
  if (!runOptionsGiven(app, {"--dataset-path", "--dataset-type", "--aprilgrid", "--result-path"},
                       !gui_quit && gui_press.empty())) {
    return 1;
  }

  const std::vector<double> noise = {accel_noise_std, gyro_noise_std,
                                     accel_bias_std, gyro_bias_std};
  // The app always frees the offset in its second solve, so the flag only
  // matters for scripted presses.
  const bool time_offset_asked = opt_cam_time_offset &&
                                 app.count("--opt-cam-time-offset") > 0 &&
                                 (gui_quit || !gui_press.empty());
  if (!optionsAreValid(noise, gui_press, time_offset_asked)) return 1;
  // WHY: without a scripted solve the flag did nothing, and the zeros it left
  // in the result look the same as a scale solved to zero.
  const bool solves = std::find(gui_press.begin(), gui_press.end(),
                                "optimize") != gui_press.end() ||
                      std::find(gui_press.begin(), gui_press.end(),
                                "run_all") != gui_press.end();
  if (opt_imu_scale && !solves) {
    std::cerr << "ERROR: --opt-imu-scale needs optimize or run_all in "
                 "--gui-press; the app never solves the IMU scale"
              << std::endl;
    return 1;
  }

  // Without presses the app starts at once, so a second start finds the
  // running one before reading anything.
  const bool app_mode = !gui_quit;
  if (!app_mode || !gui_press.empty()) {
    // WHY: an exception from a stage, for example a file it cannot read, ended
    // the program with an abort instead of exit 1.
    try {
      const bool save_yaml = (output_format == "yaml");
      basalt::CamImuCalib cv(
          dataset_path, dataset_type, aprilgrid_path, result_path,
          cache_dataset_name, skip_images, noise,
          /*show_gui=*/true, save_yaml);

      cv.setCamTopics(cam_topics);
      cv.setImuTopic(imu_topic);
      cv.setOptCamTimeOffset(opt_cam_time_offset);
      cv.setOptImuScale(opt_imu_scale);
      cv.setOptIntrinsics(opt_intr);

      // WHY: the presses carried on after a failure, so save_calib after a
      // failed or unconverged optimize overwrote the camera calibration.
      int code = 0;
      for (size_t i = 0; i < gui_press.size() && code == 0; i++) {
        code = cv.pressButton(gui_press[i]);
      }
      if (gui_quit) return code;
    } catch (const std::exception &e) {
      std::cerr << "ERROR: " << e.what() << std::endl;
      return 1;
    }
  }
  basalt::CalibAppConfig config;
  config.dataset_path = dataset_path;
  config.dataset_type = dataset_type;
  config.aprilgrid_path = aprilgrid_path;
  config.result_path = result_path;
  config.cam_topics = cam_topics;
  config.imu_topic = imu_topic;
  config.imu_cache_name = cache_dataset_name;
  config.skip_images = skip_images;
  config.save_yaml = (output_format == "yaml");
  config.imu_noise = noise;
  config.start_tab = 2;
  // The page takes absolute paths only; the command line may be relative.
  for (std::string *path : {&config.dataset_path, &config.aprilgrid_path,
                            &config.result_path}) {
    if (!path->empty()) *path = std::filesystem::absolute(*path).string();
  }
  std::string config_error;
  if (!basalt::configFromJson(basalt::configToJson(config), config,
                              config_error)) {
    std::cerr << "ERROR: " << config_error << std::endl;
    return 1;
  }
  try {
    return basalt::runCalibAppFromCli(config, !no_browser);
  } catch (const std::exception &e) {
    std::cerr << "ERROR: " << e.what() << std::endl;
    return 1;
  }
}
