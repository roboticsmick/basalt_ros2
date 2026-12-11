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

#include <CLI/CLI.hpp>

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
  int holdout_every = 0;

  CLI::App app{"Calibrate IMU"};

  app.add_option("--dataset-path", dataset_path, "Path to dataset")->required();
  app.add_option("--result-path", result_path, "Path to result folder")
      ->required();
  app.add_option("--dataset-type", dataset_type,
                 "Dataset type: euroc, bag (ROS1), bag2/mcap/db3 (ROS2), uzh, kitti")
      ->required();

  app.add_option("--aprilgrid", aprilgrid_path,
                 "Path to Aprilgrid config file)")
      ->required();

  app.add_option("--cache-name", cache_dataset_name,
                 "Name to save cached files");

  app.add_option("--skip-images", skip_images, "Number of images to skip");
  app.add_option("--cam-types", cam_types,
                 "Type of cameras (pinhole, pinhole-radtan8, ds, kb4, eucm, ucm)")
      ->required();
  app.add_option("--output-format", output_format,
                 "Output format: json (default) or yaml. "
                 "When yaml is chosen both calibration.json and calibration.yaml "
                 "are written — JSON is kept for the basalt_calibrate_imu pipeline step.");

  app.add_flag("--no-gui", no_gui,
               "Run every stage without the GUI: detect, init, optimise to "
               "convergence, save, and write per_image_reprojection.csv. "
               "Exit 0 converged, 1 a stage failed, 2 not converged.");

  app.add_option("--holdout-every", holdout_every,
                 "With --no-gui: keep every n-th frame out of the solve and "
                 "report its reprojection error separately (0 = off, else >= 2).")
      ->check(CLI::Range(0, 1000000));

  try {
    app.parse(argc, argv);
  } catch (const CLI::ParseError &e) {
    return app.exit(e);
  }

  const bool save_yaml = (output_format == "yaml");
  basalt::CamCalib cv(dataset_path, dataset_type, aprilgrid_path, result_path,
                      cache_dataset_name, skip_images, cam_types, !no_gui,
                      save_yaml);

  if (holdout_every == 1 || (holdout_every > 0 && !no_gui)) {
    std::cerr << "ERROR: --holdout-every needs --no-gui and a value of 0 or "
                 "at least 2"
              << std::endl;
    return 1;
  }
  cv.setHoldoutEvery(holdout_every);

  if (no_gui) {
    // Upper bound on optimiser iterations; the GUI's opt_until_converge
    // normally converges in tens.
    constexpr int MAX_OPT_ITERATIONS = 200;
    return cv.runHeadless(MAX_OPT_ITERATIONS);
  }

  cv.renderingLoop();

  return 0;
}
