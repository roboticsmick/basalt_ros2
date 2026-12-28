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

#include <basalt/calibration/cam_calib.h>
#include <basalt/calibration/cam_imu_calib.h>
#include <basalt/calibration/calib_app.h>
#include <basalt/calibration/calib_server.h>

#include <CLI/CLI.hpp>

#include <algorithm>
#include <filesystem>
#include <cmath>

/// @brief Check option values and combinations that CLI11 cannot.
/// @param no_gui true for a headless run.
/// @param holdout_every value of --holdout-every.
/// @param reject_px value of --reject-px.
/// @param gui_press values of --gui-press.
/// @param gui_quit value of --gui-quit.
/// @return false, after printing the reason, when a combination is refused.
// WHY: called before the dataset is loaded, so a refused run fails at once
// and never opens a window or creates the result folder.
static bool runOptionsAreValid(bool no_gui, int holdout_every,
                               double reject_px,
                               const std::vector<std::string> &gui_press,
                               bool gui_quit) {
  if (holdout_every == 1) {
    std::cerr << "ERROR: --holdout-every must be 0 or at least 2" << std::endl;
    return false;
  }
  // WHY: CLI11 parses "nan", and NaN passes its range check and every
  // comparison below, so it reached setRejectPx and aborted on its assert.
  // The lower limit is basalt::MIN_REJECT_PX.
  if (!std::isfinite(reject_px) || reject_px < 0 ||
      (reject_px > 0 && reject_px < basalt::MIN_REJECT_PX)) {
    std::cerr << "ERROR: --reject-px must be 0, or a number from 1e-6 to 1000"
              << std::endl;
    return false;
  }
  if (no_gui && (!gui_press.empty() || gui_quit)) {
    std::cerr << "ERROR: --gui-press and --gui-quit cannot be used with "
                 "--no-gui"
              << std::endl;
    return false;
  }
  const std::vector<std::string> &names = basalt::CamCalib::buttonNames();
  for (const std::string &name : gui_press) {
    if (std::find(names.begin(), names.end(), name) == names.end()) {
      std::cerr << "ERROR: --gui-press: unknown button '" << name << "'"
                << std::endl;
      return false;
    }
  }
  return true;
}

/// @brief Register the options used by --no-gui and by the run_all button.
/// @param app the command line parser to add the options to.
/// @param[out] holdout_every target of --holdout-every.
/// @param[out] radtan8_terms target of --radtan8-terms.
/// @param[out] reject_px target of --reject-px.
static void addRunOptions(CLI::App &app, int &holdout_every,
                          int &radtan8_terms, double &reject_px) {
  app.add_option("--holdout-every", holdout_every,
                 "With --no-gui or run_all: keep every n-th frame out of the "
                 "solve and report its reprojection error separately "
                 "(0 = off, else >= 2).")
      ->check(CLI::Range(0, 1000000));

  app.add_option("--radtan8-terms", radtan8_terms,
                 "With --no-gui or run_all, and pinhole-radtan8: distortion "
                 "terms to estimate. 8 = k1 k2 p1 p2 k3 k4 k5 k6 (default), "
                 "4 = k1 k2 p1 p2 with k3 to k6 fixed at 0.")
      ->check(CLI::IsMember({4, 8}));

  app.add_option("--reject-px", reject_px,
                 "With --no-gui or run_all: after the solve, leave out "
                 "corners whose reprojection error is above this many pixels "
                 "at 800 px image height (scaled by height / 800) and refit, "
                 "up to 6 passes (0 = off).")
      ->check(CLI::Range(0.0, 1000.0));
}

/// @brief Register the options that script the GUI.
/// @param app the command line parser to add the options to.
/// @param[out] gui_press target of --gui-press.
/// @param[out] gui_quit target of --gui-quit.
static void addGuiScriptOptions(CLI::App &app,
                                std::vector<std::string> &gui_press,
                                bool &gui_quit) {
  app.add_option("--gui-press", gui_press,
                 "With the GUI: press these buttons in order at start, for "
                 "example --gui-press run_all.");
  app.add_flag("--gui-quit", gui_quit,
               "With the GUI: exit after --gui-press instead of opening the "
               "app; no window opens, so no display is needed. Exit 1 if "
               "a pressed button failed, else 2 if run_all saved but did not "
               "converge, else 0.");
}

/// @brief Press the --gui-press buttons in order.
/// @return the worst exit code of the presses.
static int pressButtons(basalt::CamCalib &cv,
                        const std::vector<std::string> &gui_press) {
  int worst = 0;
  for (const std::string &name : gui_press) {
    worst = basalt::worseExitCode(worst, cv.pressButton(name));
  }
  // WHY: only the run_all code was returned, so a script whose stepwise
  // button failed still exited 0.
  return worst;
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

/// @brief The settings both steps of one recording share.
struct RunSettings {
  std::string dataset_path;
  std::string dataset_type;
  std::string aprilgrid_path;
  std::string result_path;
  std::vector<std::string> cam_topics;
  std::string imu_topic;
  int skip_images = 1;
  bool save_yaml = false;
  bool readmit_frames = false;
};

/// @brief --with-imu: the camera-IMU step after a camera step that
/// converged, as basalt_calibrate_imu --gui-press run_all --gui-quit runs it.
/// @param run the recording, grid and result folder of the camera step.
/// @param noise accelerometer noise, gyroscope noise, accelerometer bias
/// and gyroscope bias std, each finite and above 0.
/// @return 0 saved, 1 a step failed, 2 not converged.
static int runImuStep(const RunSettings &run, const std::vector<double> &noise) {
  BASALT_ASSERT(noise.size() == 4);
  std::cout << "\n=== Camera-IMU step (--with-imu) ===" << std::endl;
  basalt::CamImuCalib cv(run.dataset_path, run.dataset_type,
                         run.aprilgrid_path, run.result_path, "calib-cam-imu",
                         run.skip_images, noise, /*show_gui=*/true,
                         run.save_yaml);
  cv.setCamTopics(run.cam_topics);
  cv.setImuTopic(run.imu_topic);
  // WHY: off by default in the calibrator; without it run_all saves a
  // result whose camera time offset was never solved.
  cv.setOptCamTimeOffset(true);
  const int code = cv.pressButton("run_all");
  if (code != 0) {
    std::cerr << "The camera step is saved in " << run.result_path
              << "; the camera-IMU step ended with exit code " << code
              << " and saved nothing." << std::endl;
  }
  return code;
}

/// @brief The run options of the command line, set on a camera calibrator.
/// @param run its cam_topics and imu_topic are used.
static void applyCameraOptions(basalt::CamCalib &cv, int holdout_every,
                               int radtan8_terms, double reject_px,
                               const RunSettings &run) {
  cv.setHoldoutEvery(holdout_every);
  cv.setRadtan8Terms(radtan8_terms);
  cv.setRejectPx(reject_px);
  cv.setReadmitFrames(run.readmit_frames);
  cv.setCamTopics(run.cam_topics);
  cv.setImuTopic(run.imu_topic);
}

int main(int argc, char **argv) {
  std::string dataset_path;
  std::string dataset_type;
  std::string aprilgrid_path;
  std::string result_path;
  std::vector<std::string> cam_types;
  std::string cache_dataset_name = "calib-cam";
  int skip_images = 1;
  std::string output_format = "json";
  bool no_gui = false;
  bool readmit_frames = false;
  int holdout_every = 0;
  int radtan8_terms = 8;
  double reject_px = 0.0;
  std::vector<std::string> gui_press;
  bool gui_quit = false;
  std::vector<std::string> cam_topics;
  std::string imu_topic;
  bool no_browser = false;
  bool with_imu = false;
  std::vector<double> imu_noise = {0.02, 0.0005, 0.001, 0.0001};
  CLI::App app{"Calibrate cameras"};

  app.add_option("--dataset-path", dataset_path, "Path to dataset");
  app.add_option("--result-path", result_path, "Path to result folder");
  app.add_option("--dataset-type", dataset_type,
                 "Dataset type: euroc, bag (ROS1), bag2/mcap/db3 (ROS2), uzh, kitti");
  app.add_option("--aprilgrid", aprilgrid_path,
                 "Path to Aprilgrid config file)");

  app.add_option("--cache-name", cache_dataset_name,
                 "Name to save cached files");

  app.add_option("--skip-images", skip_images, "Number of images to skip");
  app.add_option("--cam-types", cam_types,
                 "Type of cameras (pinhole, pinhole-radtan8, ds, kb4, eucm, ucm)");
  app.add_option("--cam-topics", cam_topics,
                 "ROS 2 bag only: image topics to calibrate, camera ids in "
                 "this order (default: every image topic, alphabetical).");
  app.add_option("--imu-topic", imu_topic,
                 "ROS 2 bag only: the IMU topic to use (default: the first "
                 "IMU topic of the bag that is not under /fcu).");
  app.add_option("--output-format", output_format,
                 "Output format: json (default) or yaml. "
                 "yaml also writes calibration.yaml beside calibration.json, with "
                 "the same keys and values, with comments.");

  app.add_flag("--no-gui", no_gui,
               "Run every stage without the GUI: detect, init, optimise to "
               "convergence, save, and write per_image_reprojection.csv. "
               "Exit 0 converged, 1 a stage failed, 2 not converged or "
               "--reject-px did not settle.");

  addRunOptions(app, holdout_every, radtan8_terms, reject_px);
  app.add_flag("--readmit-frames", readmit_frames,
               "After the first solve, compute the first-guess poses again "
               "with the solved lens, add the frames that now qualify and "
               "solve again. In the app it ticks \"Retry frames left out\".");
  addGuiScriptOptions(app, gui_press, gui_quit);
  app.add_flag("--no-browser", no_browser,
               "Start the browser app without opening a browser; open the "
               "printed address yourself, for example over SSH.");
  app.add_flag("--with-imu", with_imu,
               "With --no-gui: after a camera step that converged, run the "
               "camera-IMU step into the same result folder. Exit code of "
               "the camera step when it is not 0, else of the camera-IMU "
               "step: 0 saved, 1 a step failed, 2 not converged.");
  app.add_option("--accel-noise-std", imu_noise[0],
                 "Camera-IMU step of the browser app and --with-imu: accelerometer noise std");
  app.add_option("--gyro-noise-std", imu_noise[1],
                 "Camera-IMU step of the browser app and --with-imu: gyroscope noise std");
  app.add_option("--accel-bias-std", imu_noise[2],
                 "Camera-IMU step of the browser app and --with-imu: accelerometer bias random walk std");
  app.add_option("--gyro-bias-std", imu_noise[3],
                 "Camera-IMU step of the browser app and --with-imu: gyroscope bias random walk std");

  try {
    app.parse(argc, argv);
  } catch (const CLI::ParseError &e) {
    return app.exit(e);
  }
  if (!runOptionsGiven(app, {"--dataset-path", "--dataset-type", "--aprilgrid", "--result-path", "--cam-types"},
                       !no_gui && !gui_quit && gui_press.empty())) {
    return 1;
  }

  if (!runOptionsAreValid(no_gui, holdout_every, reject_px, gui_press,
                          gui_quit)) {
    return 1;
  }

  if (with_imu) {
    if (!no_gui) {
      std::cerr << "ERROR: --with-imu needs --no-gui" << std::endl;
      return 1;
    }
    // WHY: zero, inf or NaN noise switches IMU terms off and gives a
    // result that looks finished; refused before the camera step is run.
    for (const double v : imu_noise) {
      if (!std::isfinite(v) || v <= 0) {
        std::cerr << "ERROR: the IMU noise and bias std values must be "
                     "finite and above 0"
                  << std::endl;
        return 1;
      }
    }
  }

  // Without presses the app starts at once, so a second start finds the
  // running one before reading anything.
  const bool app_mode = !no_gui && !gui_quit;
  if (!app_mode || !gui_press.empty()) {
    // WHY: an exception from a stage, for example a file it cannot read, ended
    // the program with an abort instead of exit 1.
    try {
      const bool save_yaml = (output_format == "yaml");
      const RunSettings run = {dataset_path, dataset_type, aprilgrid_path,
                               result_path,  cam_topics,   imu_topic,
                               skip_images,  save_yaml,    readmit_frames};
      if (no_gui && with_imu) {
        int code = 0;
        {
          // WHY: its own scope, so the camera step's images are freed
          // before the camera-IMU step reads the recording.
          basalt::CamCalib cam(dataset_path, dataset_type, aprilgrid_path,
                               result_path, cache_dataset_name, skip_images,
                               cam_types, /*show_gui=*/false, save_yaml);
          applyCameraOptions(cam, holdout_every, radtan8_terms, reject_px, run);
          code = cam.runHeadless(basalt::CamCalib::MAX_OPT_ITERATIONS);
        }
        if (code != 0) {
          std::cerr << "The camera step ended with exit code " << code
                    << "; the camera-IMU step was not run." << std::endl;
          return code;
        }
        return runImuStep(run, imu_noise);
      }
      basalt::CamCalib cv(dataset_path, dataset_type, aprilgrid_path, result_path,
                          cache_dataset_name, skip_images, cam_types, !no_gui,
                          save_yaml);

      applyCameraOptions(cv, holdout_every, radtan8_terms, reject_px, run);

      if (no_gui) return cv.runHeadless(basalt::CamCalib::MAX_OPT_ITERATIONS);
      if (gui_quit) return pressButtons(cv, gui_press);
      // The browser app: scripted presses first.
      (void)pressButtons(cv, gui_press);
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
  config.cam_types = cam_types;
  config.cam_topics = cam_topics;
  config.imu_topic = imu_topic;
  config.cam_cache_name = cache_dataset_name;
  config.skip_images = skip_images;
  config.save_yaml = (output_format == "yaml");
  config.holdout_every = holdout_every;
  config.holdout_on = holdout_every > 0;
  config.radtan8_terms = radtan8_terms;
  config.reject_px = reject_px;
  config.reject_on = reject_px > 0;
  config.readmit_frames = readmit_frames;
  config.imu_noise = imu_noise;
  config.start_tab = 1;
  // The page takes absolute paths only; the command line may be relative.
  for (std::string *path : {&config.dataset_path, &config.aprilgrid_path,
                            &config.result_path}) {
    if (!path->empty()) *path = std::filesystem::absolute(*path).string();
  }
  // Same rules as the page and basalt_calibrate_imu: zero, inf or NaN noise
  // values switch IMU terms off and give a result that looks finished.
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
