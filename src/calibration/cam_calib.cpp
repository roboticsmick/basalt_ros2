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
#include <basalt/calibration/calib_yaml_io.h>

#include <basalt/utils/system_utils.h>

#include <basalt/calibration/vignette.h>

#include <basalt/optimization/poses_optimize.h>

#include <basalt/serialization/headers_serialization.h>

#include <basalt/utils/filesystem.h>

#include <algorithm>
#include <cmath>
#include <ctime>
#include <sstream>

namespace basalt {

CamCalib::CamCalib(const std::string &dataset_path,
                   const std::string &dataset_type,
                   const std::string &aprilgrid_path,
                   const std::string &cache_path,
                   const std::string &cache_dataset_name, int skip_images,
                   const std::vector<std::string> &cam_types, bool show_gui,
                   bool save_yaml)
    : dataset_path(dataset_path),
      dataset_type(dataset_type),
      april_grid(aprilgrid_path),
      cache_path(ensure_trailing_slash(cache_path)),
      cache_dataset_name(cache_dataset_name),
      skip_images(skip_images),
      cam_types(cam_types),
      show_gui(show_gui),
      save_yaml_(save_yaml) {
  if (!fs::exists(cache_path)) {
    fs::create_directory(cache_path);
  }
}

CamCalib::~CamCalib() { waitForDetection(); }

const std::vector<std::pair<std::string, CamCalib::ButtonAction>> &
CamCalib::buttons() {
  const auto ready = [](const CamCalib &c) {
    return c.calibIsUsable() && !c.calib_init_poses.empty();
  };
  static const std::vector<std::pair<std::string, ButtonAction>> table = {
      {"run_all", [](CamCalib &c) { return c.runAll(); }},
      {"load_dataset", [](CamCalib &c) { return c.guiLoadDataset(); }},
      // NOTE: detection runs on its own thread, so this reports only the
      // start; pressButton checks the result after the thread ends.
      {"detect_corners",
       [](CamCalib &c) {
         c.detectCorners();
         return c.vio_dataset ? 0 : 1;
       }},
      {"init_cam_intr", [](CamCalib &c) { return c.guiInitCamIntrinsics(); }},
      // WHY: a pose cache loaded by load_dataset made this report success when
      // the press itself had returned early, so what it needs is checked
      // before it and what it makes after it.
      {"init_cam_poses",
       [ready](CamCalib &c) {
         c.waitForDetection();
         const bool can_run = c.hasCorners() && c.calibIsUsable();
         c.initCamPoses();
         return can_run && ready(c) ? 0 : 1;
       }},
      {"init_cam_extr",
       [](CamCalib &c) { return c.initCamExtrinsics() ? 0 : 1; }},
      {"init_opt", [](CamCalib &c) { return c.guiInitOptimization(); }},
      {"optimize",
       [ready](CamCalib &c) {
         const bool can_run = c.solver_ready_ && ready(c);
         c.optimize();
         return can_run ? 0 : 1;
       }},
      {"save_calib", [](CamCalib &c) { return c.guiSaveCalib(); }},
      {"compute_vign", [](CamCalib &c) { return c.guiComputeVign(); }}};
  return table;
}

const std::vector<std::string> &CamCalib::buttonNames() {
  static const std::vector<std::string> names = [] {
    std::vector<std::string> out;
    for (const auto &button : buttons()) out.push_back(button.first);
    return out;
  }();
  return names;
}

int CamCalib::pressButton(const std::string &name) {
  const auto &table = buttons();
  const auto it =
      std::find_if(table.begin(), table.end(),
                   [&name](const auto &button) { return button.first == name; });
  if (it == table.end()) {
    std::cerr << "ERROR: unknown button '" << name << "'" << std::endl;
    return 1;
  }
  const int code = it->second(*this);
  // WHY: the action returns while corner detection is still running. A
  // scripted press of the next button then read the corner map half filled,
  // found "No corners detected" and the script went on.
  waitForDetection();
  if (name == "detect_corners" && code == 0) {
    return (detectedAnyCorner() && !detect_failed_) ? 0 : 1;
  }
  return code;
}

int CamCalib::guiLoadDataset() {
  solver_ready_ = false;
  loadDataset();
  if (!vio_dataset) return 1;
  loadSavedCalib();
  // WHY: stills datasets share their synthetic timestamps, so corners cached
  // in this folder by another dataset fitted this one and were calibrated
  // without a word. run_all and --no-gui already refuse such a cache.
  if ((!calib_corners.empty() || !calib_init_poses.empty()) &&
      !cacheStampMatches()) {
    std::cerr << "WARNING: the cached corners and poses in " << cache_path
              << " are from another dataset or have no dataset stamp; not "
                 "used. Press detect_corners."
              << std::endl;
    calib_corners.clear();
    calib_corners_rejected.clear();
    calib_init_poses.clear();
    first_guess_view_.clear();
  }
  return 0;
}

int CamCalib::guiInitCamIntrinsics() {
  waitForDetection();
  // WHY: a calibration loaded by load_dataset made this report success when
  // the press itself had returned early, so what it needs is checked first.
  const bool can_run = hasCorners();
  solver_ready_ = false;
  initCamIntrinsics();
  if (!can_run || !calibIsUsable()) return 1;
  // WHY: resetCalib puts a default model in place of a name it does not know,
  // and the buttons then calibrated that one.
  if (!camTypesAreKnown()) {
    calib_opt.reset();
    return 1;
  }
  return 0;
}

bool CamCalib::camTypesAreKnown() const {
  BASALT_ASSERT(hasCalib());
  for (size_t i = 0; i < calib_opt->calib->intrinsics.size(); i++) {
    if (calib_opt->calib->intrinsics[i].getName() != cam_types[i]) {
      std::cerr << "ERROR: unknown camera model '" << cam_types[i]
                << "'. Use pinhole, pinhole-radtan8, kb4, ds, eucm or ucm."
                << std::endl;
      return false;
    }
  }
  return true;
}

void CamCalib::waitForDetection() {
  if (!processing_thread) return;
  processing_thread->join();
  processing_thread.reset();
}

bool CamCalib::detectedAnyCorner() const {
  for (const auto &kv : calib_corners) {
    if (!kv.second.corner_ids.empty()) return true;
  }
  return false;
}

bool CamCalib::calibIsUsable() const {
  return hasCalib() && basalt::calibIsUsable(*calib_opt->calib);
}

int CamCalib::guiSaveCalib() {
  // WHY: with no calibration the YAML writer read through a null pointer, and
  // a model with a non-finite focal length was written as if it were a
  // result.
  if (!calibIsUsable()) {
    std::cerr << "ERROR: no finite calibration to save" << std::endl;
    return 1;
  }
  RunFolder run(cache_path, "camera");
  if (!run.create(std::time(nullptr)) || !saveCalib(run.path())) return 1;
  // WHY: a calibration without a record was recorded as made with the topics
  // in use. One made as left, right was then labelled right, left, and the IMU
  // stage refused the correct order.
  if (!topics_unknown_ && !recordCamTopics(run.path())) return 1;
  std::vector<std::string> replaced = {CALIB_TOPICS_FILE, IMU_STATUS_FILE};
  // WHY: the status and report of a run_all stayed beside the calibration of a
  // later solve, and export_mono_intrinsics.py took them for its own.
  // After a camera-IMU step they belong to the camera run it started from.
  std::string folder;
  std::string saved;
  std::string current;
  if (!cameraResultFolder(cache_path, folder) ||
      !readWholeFile(run.path() + "calibration.json", saved) ||
      !readWholeFile(folder + "calibration.json", current) ||
      saved != current) {
    replaced.insert(replaced.end(), {REPORT_FILE, CAMERA_STATUS_FILE});
  }
  if (!run.finish(replaced)) return 1;
  if (topics_unknown_) {
    std::cout << "No " << CALIB_TOPICS_FILE
              << " written: the calibration was loaded without one. Press "
                 "init_cam_intr to start one from these images."
              << std::endl;
  }
  return 0;
}

bool CamCalib::hasCalib() const {
  return calib_opt && calib_opt->calibInitialized();
}

bool CamCalib::cacheHasNoStamp() const {
  const std::string prefix = cache_path + cache_dataset_name;
  std::error_code ec;
  const bool has_cache = fs::exists(prefix + "_detected_corners.cereal", ec) ||
                         fs::exists(prefix + "_init_poses.cereal", ec);
  return has_cache && !fs::exists(prefix + "_dataset_stamp.txt", ec);
}

bool CamCalib::cacheStampMatches() const {
  std::ifstream is(cache_path + cache_dataset_name + "_dataset_stamp.txt");
  const std::string cached((std::istreambuf_iterator<char>(is)),
                           std::istreambuf_iterator<char>());
  return cached == datasetStamp();
}

bool CamCalib::writeDatasetStamp(bool report) const {
  const std::string path =
      cache_path + cache_dataset_name + "_dataset_stamp.txt";
  std::ofstream os(path);
  os << datasetStamp();
  os.close();
  if (!os && report) std::cerr << "ERROR: cannot write " << path << std::endl;
  return static_cast<bool>(os);
}

int CamCalib::runAll() {
  BASALT_ASSERT(!blocking_detect_);
  waitForDetection();

  // A cache without a stamp was written by the buttons of an older version.
  // runHeadless refuses it as well; here the message can name the buttons.
  if (cacheHasNoStamp()) {
    std::cerr << "ERROR: " << cache_path
              << " holds cached corners or poses without a dataset stamp. "
                 "Press load_dataset and detect_corners to detect again, or "
                 "use a fresh --result-path."
              << std::endl;
    return 1;
  }

  if (solver_opts_.resetForRunAll()) {
    std::cout << "run_all: huber_thresh, stop_thresh and opt_intr set back to "
                 "their defaults"
              << std::endl;
  }

  // WHY: the solver keeps its poses and measurements between calls and
  // initOptimization only adds to them, so without a new solver a second
  // run_all solves the first run's frames again, held-out ones included.
  calib_opt.reset();
  solver_ready_ = false;

  int exit_code = 1;
  blocking_detect_ = true;
  try {
    exit_code = runHeadless(MAX_OPT_ITERATIONS);
  } catch (const std::exception &e) {
    // WHY: a throw out of a button callback ends the program. The detection
    // thread is not covered here; it catches its own.
    std::cerr << "ERROR: run_all stopped: " << e.what()
              << ". Result path: " << cache_path << std::endl;
    // A stage that stopped part way may have left these half filled;
    // detect_corners and init_cam_poses make them again.
    calib_corners.clear();
    calib_corners_rejected.clear();
    calib_init_poses.clear();
    first_guess_view_.clear();
  }
  blocking_detect_ = false;
  BASALT_ASSERT(exit_code >= 0 && exit_code <= 2);

  exit_code = finishRunAll(exit_code);
  std::cout << "run_all finished with exit code " << exit_code
            << " (0 converged, 1 a stage failed, 2 not converged or "
               "rejection did not settle)"
            << std::endl;
  return exit_code;
}

int CamCalib::finishRunAll(int exit_code) {
  if (exit_code == 1) {
    saved_calib_.reset();
    saved_poses_.clear();
    // WHY: the half-built model of a failed run stayed in the solver, where
    // save_calib wrote it out and init_opt, with no calibration object yet,
    // crashed. Leave nothing to save or draw.
    calib_opt.reset();
    reprojected_corners.clear();
    reprojected_vignette.clear();
    return exit_code;
  }
  // WHY: the held-out pose fit runs after the result is written. It holds
  // the calibration fixed, but applying its zero step still renormalises the
  // rotations, so save_calib must write the saved object to stay bit-exact.
  if (holdout_every_ > 0) {
    BASALT_ASSERT(calib_opt && saved_calib_);
    calib_opt->calib = saved_calib_;
    // WHY: the fit is one solve over all frames, so the training poses still
    // move a little. The image view and the plots show the saved poses.
    for (const auto &kv : saved_poses_) {
      calib_opt->addPoseMeasurement(kv.first, kv.second);
    }
    for (size_t i = 0; i < saved_calib_->intrinsics.size(); i++) {
      // Cannot fail: i is a camera and the list is empty.
      (void)calib_opt->setFixedIntrinsics(i, {});
    }
    calib_opt->init();
    computeProjections();
  }
  saved_calib_.reset();
  saved_poses_.clear();
  BASALT_ASSERT(hasCalib());
  return exit_code;
}

bool CamCalib::manualSolveIsLocked() {
  if (solver_ready_) {
    BASALT_ASSERT(hasCalib());
    return false;
  }
  // WHY: the solver keeps sizes and a pointer to the calibration that only
  // init_opt sets. A step before init_opt, or after load_dataset or
  // init_cam_intr replaced the calibration, read unset sizes or freed
  // memory. After run_all the solver also holds the held-out frames, and a
  // step with opt_intr on would fit the intrinsics to them.
  solver_opts_.opt_until_convg = false;
  std::cerr << "ERROR: press init_opt before optimising; the calibration "
               "was loaded, reset or saved by run_all since the solver was "
               "last set up"
            << std::endl;
  return true;
}

int CamCalib::guiInitOptimization() {
  waitForDetection();
  // WHY: initOptimization checks the solver object but not its calibration,
  // and read through a null calibration when init_opt was pressed after
  // load_dataset alone, with poses loaded from the cache.
  if (!hasCalib() || calib_init_poses.empty()) {
    std::cerr << "ERROR: nothing to initialise. Press init_cam_intr and "
                 "init_cam_poses first, or run_all."
              << std::endl;
    return 1;
  }
  // WHY: initOptimization only adds measurements. Pressing init_opt a
  // second time solved every corner twice, and after run_all the held-out
  // frames stayed in the problem.
  calib_opt->clearAprilgridMeasurements();
  // NOTE: the buttons run the plain solve. --holdout-every,
  // --radtan8-terms 4 and --reject-px belong to run_all, which scores and
  // reports what they leave out.
  for (size_t i = 0; i < calib_opt->calib->intrinsics.size(); i++) {
    // Cannot fail: i is a camera and the list is empty.
    (void)calib_opt->setFixedIntrinsics(i, {});
  }
  rejection_ = CornerRejection();
  dropped_poses_.clear();

  const int holdout_every = holdout_every_;
  holdout_every_ = 0;
  initOptimization();
  holdout_every_ = holdout_every;
  // WHY: with no usable frame the solver sees an empty system, reports
  // converged on the first step and the initial guess could be saved.
  for (size_t c = 0; c < calib_opt->calib->intrinsics.size(); c++) {
    if (!hasEnoughFrames(c)) {
      solver_ready_ = false;
      return 1;
    }
  }
  solver_ready_ = true;
  return 0;
}

int CamCalib::guiComputeVign() {
  waitForDetection();
  // WHY: computeVign reads the calibration and the vignette projections
  // without checking either, and crashed or fitted zero samples.
  if (!hasCalib() || !vio_dataset || reprojected_vignette.empty()) {
    std::cerr << "ERROR: no calibration yet; compute_vign needs a solved "
                 "calibration"
              << std::endl;
    return 1;
  }
  return computeVign() ? 0 : 1;
}

namespace {
/// @brief The estimator's curves as plain data.
/// @param num_cams cameras of the recording.
std::shared_ptr<const VignettePlot> vignettePlotOf(VignetteEstimator &ve,
                                                   size_t num_cams) {
  std::vector<std::vector<float>> log;  // per px: value, samples per camera
  ve.compute_data_log(log);
  auto plot = std::make_shared<VignettePlot>();
  plot->value.assign(num_cams, std::vector<double>());
  plot->samples.assign(num_cams, std::vector<uint32_t>());
  for (size_t cam = 0; cam < num_cams; cam++) {
    plot->value[cam].reserve(log.size());
    plot->samples[cam].reserve(log.size());
  }
  for (const std::vector<float> &row : log) {
    BASALT_ASSERT(row.size() == 2 * num_cams);
    for (size_t cam = 0; cam < num_cams; cam++) {
      plot->value[cam].push_back(static_cast<double>(row[2 * cam]));
      plot->samples[cam].push_back(static_cast<uint32_t>(row[2 * cam + 1]));
    }
  }
  return plot;
}
}  // namespace

bool CamCalib::computeVign() {
  vignette_plot_.reset();
  Eigen::aligned_vector<Eigen::Vector2d> optical_centers;
  for (size_t i = 0; i < calib_opt->calib->intrinsics.size(); i++) {
    optical_centers.emplace_back(
        calib_opt->calib->intrinsics[i].getParam().segment<2>(2));
    // WHY: the spline reaches from the optical centre to the farthest image
    // corner, so a centre far outside the image asked for any amount of memory.
    const Eigen::Vector2d size =
        calib_opt->calib->resolution[i].cast<double>();
    const Eigen::Vector2d &c = optical_centers.back();
    if (!((c + size).minCoeff() > 0 && (2 * size - c).minCoeff() > 0)) {
      std::cerr << "ERROR: the optical centre of camera " << i << " ("
                << c.transpose() << ") is more than an image away from the "
                << "image; vignette not computed" << std::endl;
      return false;
    }
  }

  std::map<TimeCamId, Eigen::aligned_vector<Eigen::Vector3d>>
      reprojected_vignette2;
  for (size_t i = 0; i < vio_dataset->get_image_timestamps().size(); i++) {
    int64_t timestamp_ns = vio_dataset->get_image_timestamps()[i];
    const std::vector<ImageData> img_vec =
        vio_dataset->get_image_data(timestamp_ns);

    for (size_t j = 0; j < calib_opt->calib->intrinsics.size(); j++) {
      TimeCamId tcid(timestamp_ns, j);

      auto it = reprojected_vignette.find(tcid);

      // WHY: detection leaves out an image of another size, but its corners
      // are still projected. One outside the calibrated size lies past the end
      // of the spline, which aborts.
      const Eigen::Vector2i &size = calib_opt->calib->resolution[j];
      if (it != reprojected_vignette.end() && img_vec[j].img.get() &&
          static_cast<int>(img_vec[j].img->w) == size[0] &&
          static_cast<int>(img_vec[j].img->h) == size[1]) {
        Eigen::aligned_vector<Eigen::Vector3d> rv;
        rv.resize(it->second.corners_proj.size());

        for (size_t k = 0; k < it->second.corners_proj.size(); k++) {
          Eigen::Vector2d pos = it->second.corners_proj[k];

          rv[k].head<2>() = pos;

          if (img_vec[j].img->InBounds(pos[0], pos[1], 1) &&
              it->second.corners_proj_success[k]) {
            double val = img_vec[j].img->interp(pos);
            val /= std::numeric_limits<uint16_t>::max();

            if (img_vec[j].exposure > 0) {
              val *= 0.001 / img_vec[j].exposure;  // bring to common exposure
            }

            rv[k][2] = val;
          } else {
            rv[k][2] = -1;
          }
        }

        reprojected_vignette2.emplace(tcid, rv);
      }
    }
  }

  VignetteEstimator ve(vio_dataset, optical_centers,
                       calib_opt->calib->resolution, reprojected_vignette2,
                       april_grid);

  ve.optimize();
  ve.compute_error(&reprojected_vignette_error);

  calib_opt->setVignette(ve.get_vign_param());

  if (!ve.save_vign_png(cache_path)) return false;
  vignette_plot_ = vignettePlotOf(ve, vio_dataset->get_num_cams());
  std::cout << "Saved vignette png files to " << cache_path << std::endl;
  return true;
}

void CamCalib::computeProjections() {
  reprojected_corners.clear();
  reprojected_vignette.clear();
  // The curves were fitted on the projections just dropped.
  vignette_plot_.reset();

  if (!calib_opt.get() || !vio_dataset.get()) return;

  for (size_t j = 0; j < vio_dataset->get_image_timestamps().size(); ++j) {
    int64_t timestamp_ns = vio_dataset->get_image_timestamps()[j];

    for (size_t i = 0; i < calib_opt->calib->intrinsics.size(); i++) {
      TimeCamId tcid(timestamp_ns, i);

      ProjectedCornerData rc, rv;

      Sophus::SE3d T_c_w_ =
          (calib_opt->getT_w_i(timestamp_ns) * calib_opt->calib->T_i_c[i])
              .inverse();

      Eigen::Matrix4d T_c_w = T_c_w_.matrix();

      calib_opt->calib->intrinsics[i].project(
          april_grid.aprilgrid_corner_pos_3d, T_c_w, rc.corners_proj,
          rc.corners_proj_success);

      calib_opt->calib->intrinsics[i].project(
          april_grid.aprilgrid_vignette_pos_3d, T_c_w, rv.corners_proj,
          rv.corners_proj_success);

      reprojected_corners.emplace(tcid, rc);
      reprojected_vignette.emplace(tcid, rv);
    }
  }
}

std::shared_ptr<const CalibOverlay> CamCalib::overlay() const {
  auto out = std::make_shared<CalibOverlay>();
  if (!vio_dataset) return out;
  out->timestamps = vio_dataset->get_image_timestamps();
  out->num_cams = vio_dataset->get_num_cams();
  BASALT_ASSERT(calib_opt == nullptr || !calib_opt->calibInitialized() ||
                calib_opt->calib->intrinsics.size() == out->num_cams);
  out->solved = calib_opt != nullptr && !reprojected_corners.empty();
  if (out->solved) out->angle_errors.resize(out->num_cams);
  const CalibInitPoseMap &drawn_poses =
      first_guess_view_.empty() ? calib_init_poses : first_guess_view_;
  for (const int64_t t_ns : out->timestamps) {
    for (size_t cam_id = 0; cam_id < out->num_cams; cam_id++) {
      const TimeCamId tcid(t_ns, cam_id);
      const auto cc_it = calib_corners.find(tcid);
      if (cc_it == calib_corners.end()) continue;
      const auto init_it = drawn_poses.find(tcid);
      const auto proj_it = reprojected_corners.find(tcid);
      FrameOverlayState state = frameOverlayState(
          tcid, cc_it->second.corner_ids.size(), MIN_CORNERS,
          out->solved && calib_opt->hasPose(t_ns), holdout_frames_,
          rejection_);
      if (state.has_pose && !state.held_out &&
          proj_it != reprojected_corners.end()) {
        const Eigen::Matrix4d T_c_w =
            (calib_opt->getT_w_i(t_ns) * calib_opt->calib->T_i_c[cam_id])
                .inverse()
                .matrix();
        addAngleErrors(cc_it->second, proj_it->second, state, T_c_w,
                       april_grid.aprilgrid_corner_pos_3d,
                       out->angle_errors[cam_id]);
      }
      out->frames.emplace(
          tcid,
          makeFrameOverlay(
              cc_it->second, cornersOrEmpty(calib_corners_rejected, tcid),
              init_it == drawn_poses.end() ? nullptr : &init_it->second,
              proj_it == reprojected_corners.end() ? nullptr : &proj_it->second,
              std::move(state)));
    }
  }
  return out;
}

void CamCalib::detectCorners() {
  if (!vio_dataset) {
    std::cerr << "No dataset loaded. Press load_dataset first." << std::endl;
    return;
  }

  waitForDetection();

  // WHY: the poses belong to the corners being replaced. Cleared here and not
  // on the detection thread, which owns only the corner maps.
  calib_init_poses.clear();
  first_guess_view_.clear();

  processing_thread.reset(new std::thread([this]() {
    detectAndCacheCorners();
  }));

  if (!show_gui || blocking_detect_) waitForDetection();
}

void CamCalib::detectAndCacheCorners() {
  BASALT_ASSERT(vio_dataset);
  const std::string path =
      cache_path + cache_dataset_name + "_detected_corners.cereal";
  const std::string tmp_path = path + ".tmp";
  detect_failed_ = false;
  std::cout << "Started detecting corners" << std::endl;

  // WHY: this runs on the detection thread, where no caller can catch. The
  // cereal writer throws when the result path cannot be written, and an
  // exception that leaves a thread ends the program, GUI or not.
  try {
    CalibHelper::detectCorners(vio_dataset, april_grid, calib_corners,
                               calib_corners_rejected);
    if (cancelRequested()) throw std::runtime_error("cancelled");
    // WHY: written beside the cache and renamed, so a write that fails
    // cannot damage or remove a cache from an earlier detection.
    std::ofstream os(tmp_path, std::ios::binary);
    cereal::BinaryOutputArchive archive(os);
    archive(calib_corners);
    archive(calib_corners_rejected);
    os.close();
    if (!os) throw std::runtime_error("the file could not be closed");
    // WHY: the stamp written below covers both caches, so poses made from
    // the corners of another dataset passed as this one's. They go before the
    // new corners are put in place.
    fs::remove(cache_path + cache_dataset_name + "_init_poses.cereal");
    fs::rename(tmp_path, path);
  } catch (const std::exception &e) {
    std::cerr << "ERROR: corners not detected or not cached in " << tmp_path
              << ": " << e.what() << std::endl;
    std::error_code ec;
    (void)fs::remove(tmp_path, ec);  // may not exist
    // WHY: detection may have stopped part way, and runHeadless goes on
    // with whatever corners it finds. With none it stops with exit 1.
    calib_corners.clear();
    calib_corners_rejected.clear();
    detect_failed_ = true;
    return;
  }
  // WHY: only runHeadless wrote the stamp, so a cache made by this button
  // was refused by every later run_all or --no-gui run in the folder.
  // runHeadless writes the stamp again and reports a failure itself.
  const bool headless_follows = !show_gui || blocking_detect_;
  if (!writeDatasetStamp(!headless_follows)) {
    // WHY: the stamp of another dataset may still be there, and a later run
    // of that dataset would take this cache as its own.
    std::error_code ec;
    const bool removed = fs::remove(path, ec);
    std::cerr << "ERROR: " << (removed ? "removed " : "could not remove ")
              << path << (removed ? "" : " (" + ec.message() + ")")
              << "; its dataset stamp could not be written" << std::endl;
    detect_failed_ = true;
    return;
  }

  std::cout << "Done detecting corners. Saved them here: " << path
            << std::endl;
}

void CamCalib::initCamIntrinsics() {
  if (calib_corners.empty()) {
    std::cerr << "No corners detected. Press detect_corners to start corner "
                 "detection."
              << std::endl;
    return;
  }

  std::cout << "\n=== Started camera intrinsics initialization ===" << std::endl;
  std::cout << "Number of cameras: " << vio_dataset->get_num_cams() << std::endl;
  std::cout << "Number of camera types specified: " << cam_types.size() << std::endl;
  std::cout << "Camera models: ";
  for (size_t i = 0; i < cam_types.size(); i++) {
    std::cout << cam_types[i] << " ";
  }
  std::cout << std::endl;

  std::cout << "Total corner detections across all cameras: " << calib_corners.size() << std::endl;

  // Count detections per camera
  std::vector<int> corners_per_cam(vio_dataset->get_num_cams(), 0);
  for (const auto& kv : calib_corners) {
    size_t cam_id = kv.first.cam_id;
    if (cam_id < corners_per_cam.size()) {
      corners_per_cam[cam_id]++;
    }
  }

  for (size_t i = 0; i < corners_per_cam.size(); i++) {
    std::cout << "  Camera " << i << ": " << corners_per_cam[i] << " detections" << std::endl;
  }

  // WHY: the size probe indexed the timestamp past the last frame and read a
  // null image when no frame had an image for every camera, as in a bag
  // whose frames of one camera are all skipped as malformed; it segfaulted.
  Eigen::aligned_vector<Eigen::Vector2i> resolution;
  if (!cameraImageSizes(*vio_dataset, resolution)) {
    std::cerr << "ERROR: no frame has an image from every camera, so the "
                 "image size is unknown; intrinsics not initialised"
              << std::endl;
    // Nothing is left to draw from a calibration loaded earlier.
    calib_opt.reset();
    reprojected_corners.clear();
    reprojected_vignette.clear();
    return;
  }

  if (!calib_opt) calib_opt.reset(new PosesOptimization);

  std::cout << "Calling resetCalib..." << std::endl;
  calib_opt->resetCalib(vio_dataset->get_num_cams(), cam_types);
  topics_unknown_ = false;
  std::cout << "resetCalib completed successfully" << std::endl;

  std::vector<bool> cam_initialized(vio_dataset->get_num_cams(), false);

  int inc = 1;
  if (vio_dataset->get_image_timestamps().size() > 100) inc = 3;

  std::cout << "\n=== Phase 1: Single-Frame Initialization ===" << std::endl;
  std::cout << "  Attempting to estimate initial parameters from individual frames with detected corners." << std::endl;
  std::cout << "  Target models: ";
  for (size_t j = 0; j < vio_dataset->get_num_cams(); j++) {
    std::cout << "cam" << j << "=" << cam_types[j];
    if (j < vio_dataset->get_num_cams() - 1) std::cout << ", ";
  }
  std::cout << std::endl;

  for (size_t j = 0; j < vio_dataset->get_num_cams(); j++) {
    std::cout << "\n--- Camera " << j << " (target model: " << cam_types[j] << ") ---" << std::endl;

    size_t null_image_count = 0;
    size_t frames_checked = 0;

    for (size_t i = 0; i < vio_dataset->get_image_timestamps().size();
         i += inc) {
      const int64_t timestamp_ns = vio_dataset->get_image_timestamps()[i];
      const std::vector<basalt::ImageData> &img_vec =
          vio_dataset->get_image_data(timestamp_ns);
      frames_checked++;

      // Validate image data
      if (j >= img_vec.size()) {
        null_image_count++;
        continue;
      }

      if (!img_vec[j].img) {
        null_image_count++;
        continue;
      }

      TimeCamId tcid(timestamp_ns, j);

      if (calib_corners.find(tcid) != calib_corners.end()) {
        CalibCornerData cid = calib_corners.at(tcid);

        std::cout << "  Found " << cid.corners.size() << " corners at frame " << i
                  << " (image size: " << img_vec[j].img->w << "x" << img_vec[j].img->h << ")" << std::endl;

        Eigen::Vector4d init_intr;

        bool success = CalibHelper::initializeIntrinsics(
            cid.corners, cid.corner_ids, april_grid, img_vec[j].img->w,
            img_vec[j].img->h, init_intr);

        if (success) {
          cam_initialized[j] = true;
          std::cout << "  ✓ Camera " << j << " initialized with intrinsics: ["
                    << init_intr.transpose() << "]" << std::endl;
          calib_opt->calib->intrinsics[j].setFromInit(init_intr);
          break;
        } else {
          std::cout << "  × Initialization failed for this frame, trying next..." << std::endl;
        }
      }
    }

    if (!cam_initialized[j]) {
      std::cout << "  ⚠ Camera " << j << ": Single-frame initialization unsuccessful." << std::endl;
      std::cout << "    Will use multi-frame method to estimate initial parameters." << std::endl;
    }

    if (null_image_count > 0) {
      std::cout << "  (Skipped " << null_image_count << "/" << frames_checked
                << " frames without images for this camera)" << std::endl;
    }
  }

  // Try perfect pinhole initialization for cameras that are not initalized.
  // NOTE: This estimates fx, fy, cx, cy as a starting point. The optimizer will
  // then refine ALL parameters (including distortion) for the requested model.
  std::cout << "\n=== Phase 2: Multi-Frame Initialization ===" << std::endl;
  std::cout << "  For cameras not initialized in Phase 1, estimating fx, fy, cx, cy" << std::endl;
  std::cout << "  using corners from multiple frames (more robust)." << std::endl;
  std::cout << "  Distortion parameters start at 0 and will be refined during optimization." << std::endl;
  for (size_t j = 0; j < vio_dataset->get_num_cams(); j++) {
    if (!cam_initialized[j]) {
      std::cout << "\nEstimating initial parameters for camera " << j
                << " (target model: " << cam_types[j] << ")" << std::endl;
      std::vector<CalibCornerData *> pinhole_corners;
      int w = 0;
      int h = 0;
      size_t null_count = 0;

      for (size_t i = 0; i < vio_dataset->get_image_timestamps().size();
           i += inc) {
        const int64_t timestamp_ns = vio_dataset->get_image_timestamps()[i];
        const std::vector<basalt::ImageData> &img_vec =
            vio_dataset->get_image_data(timestamp_ns);

        // Validate before accessing
        if (j >= img_vec.size()) {
          null_count++;
          continue;
        }

        if (!img_vec[j].img) {
          null_count++;
          continue;
        }

        TimeCamId tcid(timestamp_ns, j);

        auto it = calib_corners.find(tcid);
        if (it != calib_corners.end()) {
          if (it->second.corners.size() > 8) {
            pinhole_corners.emplace_back(&it->second);
          }
        }

      }
      // The last image may be one of another size, which detection left out.
      w = resolution[j][0];
      h = resolution[j][1];

      std::cout << "  Pinhole corners collected: " << pinhole_corners.size()
                << " (image: " << w << "x" << h << ")"
                << " [skipped " << null_count << " null frames]" << std::endl;

      if (w <= 0 || h <= 0) {
        std::cerr << "ERROR: Invalid image dimensions for camera " << j
                  << ": " << w << "x" << h << std::endl;
        std::cerr << "This means no valid images were loaded for this camera!" << std::endl;
        continue;
      }

      BASALT_ASSERT(w > 0 && h > 0);

      Eigen::Vector4d init_intr;

      bool success = CalibHelper::initializeIntrinsicsPinhole(
          pinhole_corners, april_grid, w, h, init_intr);

      if (success) {
        cam_initialized[j] = true;

        std::cout << "  ✓ Camera " << j << " initial estimate: fx=" << init_intr[0]
                  << ", fy=" << init_intr[1] << ", cx=" << init_intr[2]
                  << ", cy=" << init_intr[3] << std::endl;
        std::cout << "    (Distortion params initialized to 0, will be optimized for "
                  << cam_types[j] << " model)" << std::endl;
        // WHY: this start ignores distortion. From it, ds and kb4 solved on
        // under half of a recording's frames and nothing said so.
        if (cam_types[j] != "pinhole" && cam_types[j] != "pinhole-radtan8") {
          std::cerr << "WARNING: the first guess for camera " << j
                    << " is a pinhole fit, because the method for curved "
                       "lenses found no start. For a " << cam_types[j]
                    << " lens that start can leave frames out of the solve; "
                       "check frames_used against frames_usable."
                    << std::endl;
        }
        calib_opt->calib->intrinsics[j].setFromInit(init_intr);
      } else {
        std::cerr << "  ✗ Failed to estimate initial parameters for camera " << j << std::endl;
      }
    }
  }

  std::cout << "\n=== Initialization Complete ===" << std::endl;
  std::cout << "Initial parameter estimates ready for optimization:" << std::endl;
  for (size_t j = 0; j < vio_dataset->get_num_cams(); j++) {
    std::cout << "  Cam " << j << " (" << cam_types[j] << "): "
              << calib_opt->calib->intrinsics[j].getParam().transpose()
              << std::endl;
  }
  std::cout << "\nNext steps:" << std::endl;
  std::cout << "  1. init_cam_poses  - Estimate camera poses from corners" << std::endl;
  std::cout << "  2. init_cam_extr   - Compute camera-to-camera transforms" << std::endl;
  std::cout << "  3. init_opt        - Initialize optimization" << std::endl;
  std::cout << "  4. optimize        - Refine ALL parameters (including distortion)" << std::endl;
  std::cout << "  5. save_calib      - Save final calibration.json" << std::endl;

  calib_opt->setResolution(resolution);
}

void CamCalib::initCamPoses() {
  if (calib_corners.empty()) {
    std::cerr << "No corners detected. Press detect_corners to start corner "
                 "detection."
              << std::endl;
    return;
  }

  if (!calib_opt.get() || !calib_opt->calibInitialized()) {
    std::cerr << "No initial intrinsics. Press init_intrinsics initialize "
                 "intrinsics"
              << std::endl;
    return;
  }

  waitForDetection();

  std::cout << "\n=== Started initial camera pose computation ===" << std::endl;

  // Validate all cameras are initialized
  std::cout << "Checking camera initialization status:" << std::endl;
  bool all_cameras_initialized = true;
  for (size_t i = 0; i < calib_opt->calib->intrinsics.size(); i++) {
    // Check if intrinsics are valid (non-zero focal length)
    const auto& intr = calib_opt->calib->intrinsics[i];
    bool is_valid = (intr.getParam()[0] > 0 && intr.getParam()[1] > 0);
    std::cout << "  Camera " << i << ": " << (is_valid ? "✓ VALID" : "✗ NOT INITIALIZED")
              << " (fx=" << intr.getParam()[0] << ", fy=" << intr.getParam()[1] << ")" << std::endl;
    if (!is_valid) {
      all_cameras_initialized = false;
    }
  }

  if (!all_cameras_initialized) {
    std::cerr << "\nERROR: Not all cameras were initialized!" << std::endl;
    std::cerr << "This usually means:" << std::endl;
    std::cerr << "  1. Not enough AprilGrid detections for some cameras" << std::endl;
    std::cerr << "  2. Camera model mismatch (try 'kb4' instead of 'ds')" << std::endl;
    std::cerr << "  3. AprilGrid dimensions are incorrect" << std::endl;
    std::cerr << "\nTip: Camera 0 (/colour/image_raw) failed - try '--cam-types kb4 ds ds' instead" << std::endl;
    return;
  }

  std::cout << "All cameras initialized successfully, computing poses..." << std::endl;

  try {
    first_guess_view_.clear();
    CalibHelper::initCamPoses(calib_opt->calib,
                              april_grid.aprilgrid_corner_pos_3d,
                              this->calib_corners, this->calib_init_poses);
  } catch (const std::exception& e) {
    std::cerr << "ERROR during pose computation: " << e.what() << std::endl;
    return;
  }

  std::string path = cache_path + cache_dataset_name + "_init_poses.cereal";
  // WHY: cereal throws when a write comes up short, which ended the program.
  // A run without its pose cache would leave an older one behind, so it fails.
  if (!replaceFile(path, [this](std::ofstream &os) {
        cereal::BinaryOutputArchive archive(os);
        archive(calib_init_poses);
      })) {
    calib_init_poses.clear();
    first_guess_view_.clear();
    return;
  }

  std::cout << "Done initial camera pose computation. Saved them here: " << path
            << std::endl;
}

bool CamCalib::initCamExtrinsics() {
  if (calib_init_poses.empty()) {
    std::cerr << "No initial camera poses. Press init_cam_poses initialize "
                 "camera poses "
              << std::endl;
    return false;
  }

  if (!calib_opt.get() || !calib_opt->calibInitialized()) {
    std::cerr << "No initial intrinsics. Press init_intrinsics initialize "
                 "intrinsics"
              << std::endl;
    return false;
  }

  // Camera graph. Stores the edge from i to j with weight w and timestamp. i
  // and j should be sorted;
  std::map<std::pair<size_t, size_t>, std::pair<int, int64_t>> cam_graph;

  // Construct the graph.
  for (size_t i = 0; i < vio_dataset->get_image_timestamps().size(); i++) {
    int64_t timestamp_ns = vio_dataset->get_image_timestamps()[i];

    for (size_t cam_i = 0; cam_i < vio_dataset->get_num_cams(); cam_i++) {
      TimeCamId tcid_i(timestamp_ns, cam_i);

      auto it = calib_init_poses.find(tcid_i);
      if (it == calib_init_poses.end() || it->second.num_inliers < MIN_CORNERS)
        continue;

      for (size_t cam_j = cam_i + 1; cam_j < vio_dataset->get_num_cams();
           cam_j++) {
        TimeCamId tcid_j(timestamp_ns, cam_j);

        auto it2 = calib_init_poses.find(tcid_j);
        if (it2 == calib_init_poses.end() ||
            it2->second.num_inliers < MIN_CORNERS)
          continue;

        std::pair<size_t, size_t> edge_id(cam_i, cam_j);

        int curr_weight = cam_graph[edge_id].first;
        int new_weight =
            std::min(it->second.num_inliers, it2->second.num_inliers);

        if (curr_weight < new_weight) {
          cam_graph[edge_id] = std::make_pair(new_weight, timestamp_ns);
        }
      }
    }
  }

  std::vector<bool> cameras_initialized(vio_dataset->get_num_cams(), false);
  cameras_initialized[0] = true;
  size_t last_camera = 0;
  calib_opt->calib->T_i_c[0] = Sophus::SE3d();  // Identity

  auto next_max_weight_edge = [&](size_t cam_id) {
    int max_weight = -1;
    std::pair<int, int64_t> res(-1, -1);

    for (size_t i = 0; i < vio_dataset->get_num_cams(); i++) {
      if (cameras_initialized[i]) continue;

      std::pair<size_t, size_t> edge_id;

      if (i < cam_id) {
        edge_id = std::make_pair(i, cam_id);
      } else if (i > cam_id) {
        edge_id = std::make_pair(cam_id, i);
      }

      auto it = cam_graph.find(edge_id);
      if (it != cam_graph.end() && max_weight < it->second.first) {
        max_weight = it->second.first;
        res.first = i;
        res.second = it->second.second;
      }
    }

    return res;
  };

  for (size_t i = 0; i < vio_dataset->get_num_cams() - 1; i++) {
    std::pair<int, int64_t> res = next_max_weight_edge(last_camera);

    std::cout << "Initializing camera pair " << last_camera << " " << res.first
              << std::endl;

    if (res.first >= 0) {
      size_t new_camera = res.first;

      TimeCamId tcid_last(res.second, last_camera);
      TimeCamId tcid_new(res.second, new_camera);

      calib_opt->calib->T_i_c[new_camera] =
          calib_opt->calib->T_i_c[last_camera] *
          calib_init_poses.at(tcid_last).T_a_c.inverse() *
          calib_init_poses.at(tcid_new).T_a_c;

      last_camera = new_camera;
      cameras_initialized[last_camera] = true;
    }
  }

  std::cout << "Done camera extrinsics initialization:" << std::endl;
  for (size_t j = 0; j < vio_dataset->get_num_cams(); j++) {
    std::cout << "T_c0_c" << j << ":\n"
              << calib_opt->calib->T_i_c[j].matrix() << std::endl;
  }

  bool all_connected = true;
  for (size_t j = 0; j < cameras_initialized.size(); j++) {
    if (!cameras_initialized[j]) {
      std::cerr << "Camera " << j
                << " shares no frame with the others; its extrinsics stay "
                   "identity"
                << std::endl;
      all_connected = false;
    }
  }
  return all_connected;
}

void CamCalib::initOptimization() {
  if (!calib_opt) {
    std::cerr << "Calibration is not initialized. Initialize calibration first!"
              << std::endl;
    return;
  }

  if (calib_init_poses.empty()) {
    std::cerr << "No initial camera poses. Press init_cam_poses initialize "
                 "camera poses "
              << std::endl;
    return;
  }

  calib_opt->setAprilgridCorners3d(april_grid.aprilgrid_corner_pos_3d);

  std::unordered_set<TimeCamId> invalid_frames;
  for (const auto &kv : calib_corners) {
    if (kv.second.corner_ids.size() < MIN_CORNERS)
      invalid_frames.insert(kv.first);
  }

  holdout_frames_.clear();
  for (size_t j = 0; j < vio_dataset->get_image_timestamps().size(); ++j) {
    int64_t timestamp_ns = vio_dataset->get_image_timestamps()[j];

    // Held-out frames stay out of the solve; fitHoldoutPoses adds them later.
    if (isHoldoutIndex(j)) {
      holdout_frames_.insert(timestamp_ns);
      for (size_t cam_id = 0; cam_id < calib_opt->calib->T_i_c.size();
           cam_id++) {
        invalid_frames.emplace(timestamp_ns, cam_id);
      }
      continue;
    }

    int max_inliers = -1;
    int max_inliers_idx = -1;

    for (size_t cam_id = 0; cam_id < calib_opt->calib->T_i_c.size(); cam_id++) {
      TimeCamId tcid(timestamp_ns, cam_id);
      const auto cp_it = calib_init_poses.find(tcid);
      if (cp_it != calib_init_poses.end()) {
        if ((int)cp_it->second.num_inliers > max_inliers) {
          max_inliers = cp_it->second.num_inliers;
          max_inliers_idx = cam_id;
        }
      }
    }

    if (max_inliers >= (int)MIN_CORNERS) {
      TimeCamId tcid(timestamp_ns, max_inliers_idx);
      const auto cp_it = calib_init_poses.find(tcid);

      // Initial pose
      calib_opt->addPoseMeasurement(
          timestamp_ns, cp_it->second.T_a_c *
                            calib_opt->calib->T_i_c[max_inliers_idx].inverse());
    } else {
      // Set all frames invalid if we do not have initial pose
      for (size_t cam_id = 0; cam_id < calib_opt->calib->T_i_c.size();
           cam_id++) {
        invalid_frames.emplace(timestamp_ns, cam_id);
      }
    }
  }

  // WHY: calib_corners is a concurrent hash map filled by the parallel corner
  // detector, so its iteration order is not guaranteed to repeat. The solver
  // sums measurements in the order they are added, and a different order
  // changes the last bits of the result. Sorting fixes the order.
  std::vector<TimeCamId> ordered_frames;
  ordered_frames.reserve(calib_corners.size());
  for (const auto &kv : calib_corners) {
    if (invalid_frames.count(kv.first) == 0)
      ordered_frames.emplace_back(kv.first);
  }
  std::sort(ordered_frames.begin(), ordered_frames.end(),
            [](const TimeCamId &a, const TimeCamId &b) {
              return a.frame_id != b.frame_id ? a.frame_id < b.frame_id
                                              : a.cam_id < b.cam_id;
            });
  for (const TimeCamId &tcid : ordered_frames) {
    const CalibCornerData &corners = calib_corners.at(tcid);
    calib_opt->addAprilgridMeasurement(tcid.frame_id, tcid.cam_id,
                                       corners.corners, corners.corner_ids);
  }

  calib_opt->init();
  computeProjections();

  std::cout << "Initialized optimization." << std::endl;
}  // namespace basalt

void CamCalib::loadCachedCorners() {
  std::string path =
      cache_path + cache_dataset_name + "_detected_corners.cereal";

  std::ifstream is(path, std::ios::binary);

  calib_corners.clear();
  calib_corners_rejected.clear();
  if (is.good()) {
    // WHY: a truncated cache made cereal throw and ended the program at
    // load_dataset and in --no-gui runs. It counts as no cache.
    try {
      cereal::BinaryInputArchive archive(is);
      archive(calib_corners);
      archive(calib_corners_rejected);
    } catch (const std::exception &e) {
      std::cerr << "WARNING: " << path << " cannot be read (" << e.what()
                << "); corners have to be detected again" << std::endl;
      calib_corners.clear();
      calib_corners_rejected.clear();
      return;
    }

    // WHY: the cache was trusted as written. An entry for a timestamp or
    // camera this run does not have, with corner ids off the grid, with
    // arrays of different lengths or with a non-finite corner reached the
    // solver and indexed past the poses, the intrinsics or the grid, or
    // turned the cost into NaN. Entries that do not fit are dropped here,
    // before any stage reads them.
    const size_t dropped = dropForeignCorners(
        calib_corners, vio_dataset->get_image_timestamps(),
        vio_dataset->get_num_cams(),
        april_grid.aprilgrid_corner_pos_3d.size());
    // Rejected corners are only drawn, so their ids are not range checked.
    (void)dropForeignCorners(calib_corners_rejected,
                             vio_dataset->get_image_timestamps(),
                             vio_dataset->get_num_cams(), 0);
    if (dropped > 0) {
      std::cerr << "WARNING: ignored " << dropped
                << " cached corner set(s) that do not fit this dataset or "
                   "grid"
                << std::endl;
    }

    std::cout << "Loaded detected corners from: " << path << std::endl;
  } else {
    std::cout << "No pre-processed detected corners found" << std::endl;
  }
}

void CamCalib::loadCachedInitPoses() {
  std::string path = cache_path + cache_dataset_name + "_init_poses.cereal";

  std::ifstream is(path, std::ios::binary);

  calib_init_poses.clear();

  first_guess_view_.clear();
  if (is.good()) {
    try {
      cereal::BinaryInputArchive archive(is);
      archive(calib_init_poses);
    } catch (const std::exception &e) {
      std::cerr << "WARNING: " << path << " cannot be read (" << e.what()
                << "); initial poses have to be computed again" << std::endl;
      calib_init_poses.clear();
      first_guess_view_.clear();
      return;
    }
    const size_t dropped =
        dropForeignPoses(calib_init_poses, vio_dataset->get_image_timestamps(),
                         vio_dataset->get_num_cams());
    if (dropped > 0) {
      std::cerr << "WARNING: ignored " << dropped
                << " cached initial pose(s) that do not fit this dataset"
                << std::endl;
    }

    std::cout << "Loaded initial poses from: " << path << std::endl;
  } else {
    std::cout << "No pre-processed initial poses found" << std::endl;
  }
}

void CamCalib::loadDataset() {
  // Detection reads the dataset and fills the corner maps on its own thread.
  waitForDetection();
  // WHY: a refused load left the corners, poses and solver of the load before
  // it, and the next button used them with a null dataset.
  vio_dataset.reset();
  calib_opt.reset();
  calib_corners.clear();
  calib_corners_rejected.clear();
  calib_init_poses.clear();
  first_guess_view_.clear();
  reprojected_corners.clear();
  reprojected_vignette.clear();
  solver_ready_ = false;
  // WHY: the lock of an earlier large load stayed while a small one was
  // loaded, and refused other large runs with nothing large in memory. A
  // shared recording came with its lock.
  const VioDatasetPtr shared = std::move(shared_dataset_);
  shared_dataset_.reset();
  if (!shared) releaseLargeRunLock();

  // Releases the one-large-run lock on every refusal below.
  LargeRunLockGuard lock_guard;
  if (shared) {
    std::cout << "Recording: already loaded by the preview" << std::endl;
    vio_dataset = shared;
  } else {
    std::error_code cache_error;
    const bool corners_cached =
        fs::exists(cache_path + cache_dataset_name + "_detected_corners.cereal",
                   cache_error);
    if (!reserveMemoryForRun(dataset_type, dataset_path, cam_topics_,
                             refuse_low_ram_, corners_cached)) {
      return;
    }
    basalt::DatasetIoInterfacePtr dataset_io =
        basalt::DatasetIoFactory::getDatasetIo(dataset_type, false,
                                               cam_topics_, imu_topic_);
    if (!dataset_io) return;

    dataset_io->read(dataset_path);

    vio_dataset = dataset_io->get_data();
  }

  // WHY: a camera-count mismatch aborted later in resetCalib's assert (GUI)
  // or reached the solver with the wrong model list. Refuse it at load.
  if (!vio_dataset || cam_types.size() != vio_dataset->get_num_cams()) {
    std::cerr << "ERROR: dataset has "
              << (vio_dataset ? vio_dataset->get_num_cams() : 0)
              << " camera(s) but " << cam_types.size()
              << " --cam-types were given" << std::endl;
    vio_dataset.reset();
    return;
  }

  // A dataset without images has nothing to calibrate; refuse it at load
  // with its own message.
  if (vio_dataset->get_image_timestamps().empty()) {
    std::cerr << "ERROR: dataset has no images: " << dataset_path << std::endl;
    vio_dataset.reset();
    return;
  }

  if (skip_images > 1) {
    std::vector<int64_t> new_image_timestamps;
    for (size_t i = 0; i < vio_dataset->get_image_timestamps().size(); i++) {
      if (i % skip_images == 0)
        new_image_timestamps.push_back(vio_dataset->get_image_timestamps()[i]);
    }

    vio_dataset->get_image_timestamps() = new_image_timestamps;
  }

  loadCachedCorners();

  loadCachedInitPoses();
  lock_guard.keep();
}

void CamCalib::loadSavedCalib() {
  BASALT_ASSERT(vio_dataset);
  topics_unknown_ = false;
  calib_opt.reset(new PosesOptimization);
  std::string folder;
  if (!cameraResultFolder(cache_path, folder)) {
    std::cerr << "WARNING: no calibration is loaded; init_cam_intr starts one"
              << std::endl;
    return;
  }
  calib_opt->loadCalib(folder);
  if (!hasCalib()) return;
  // WHY: the camera count of the file was never compared with the dataset. A
  // one-camera file and a stereo bag read and wrote past the extrinsics.
  const Calibration<double> &calib = *calib_opt->calib;
  const size_t num_cams = vio_dataset->get_num_cams();
  if (calibIsUsable() && isCameraImuResult(calib)) {
    std::cerr << "WARNING: " << folder
              << "calibration.json is a camera-IMU result; it is not loaded. "
                 "To keep it, make the new camera calibration in another "
                 "--result-path"
              << std::endl;
    calib_opt.reset(new PosesOptimization);
    return;
  }
  // WHY: the topics were not compared either. save_calib without a solve then
  // recorded the calibration of one camera as that of another, and the IMU
  // stage accepted it.
  if (calib.intrinsics.size() == num_cams && calib.T_i_c.size() == num_cams &&
      calib.resolution.size() == num_cams && calibIsUsable() &&
      imageSizesMatch(*vio_dataset, calib) &&
      calibTopicsMatch(folder, cam_topics_)) {
    std::error_code ec;
    topics_unknown_ =
        !cam_topics_.empty() && !fs::exists(folder + CALIB_TOPICS_FILE, ec);
    return;
  }
  std::cerr << "WARNING: " << folder << "calibration.json has "
            << calib.intrinsics.size() << " intrinsics, " << calib.T_i_c.size()
            << " extrinsics and " << calib.resolution.size()
            << " image sizes for a dataset of " << num_cams
            << " camera(s), other --cam-topics, another image size, or values "
               "that cannot be used; it is not loaded"
            << std::endl;
  calib_opt.reset(new PosesOptimization);
}

void CamCalib::optimize() {
  waitForDetection();
  if (manualSolveIsLocked()) return;
  optimizeWithParam(true);
}

bool CamCalib::optimizeWithParam(bool print_info,
                                 std::map<std::string, double> *stats) {
  // The detection thread may still be running.
  waitForDetection();
  if (calib_init_poses.empty()) {
    std::cerr << "No initial camera poses. Press init_cam_poses initialize "
                 "camera poses "
              << std::endl;
    return true;
  }

  if (!calib_opt.get() || !calib_opt->calibInitialized()) {
    std::cerr << "No initial intrinsics. Press init_intrinsics initialize "
                 "intrinsics"
              << std::endl;
    return true;
  }

  bool converged = true;

  if (calib_opt) {
    // calib_opt->compute_projections();
    double error;
    double reprojection_error;
    int num_points;

    // WHY: a Huber threshold of zero or less gives meaningless weights.
    // Nothing sets one today; the check stays for the next caller that can.
    if (!(solver_opts_.huber_thresh > 0)) {
      std::cerr << "ERROR: huber_thresh must be above 0, got "
                << solver_opts_.huber_thresh
                << "; step skipped" << std::endl;
      solver_opts_.opt_until_convg = false;
      return false;
    }

    auto start = std::chrono::high_resolution_clock::now();

    const CamSolverOptions &o = solver_opts_;
    converged = calib_opt->optimize(o.opt_intr, o.huber_thresh, o.stop_thresh,
                                    error,
                                    num_points, reprojection_error);

    auto finish = std::chrono::high_resolution_clock::now();
    if (!std::isfinite(error)) solver_opts_.opt_until_convg = false;

    if (stats) {
      stats->clear();

      stats->emplace("energy_error", error);
      stats->emplace("num_points", num_points);
      stats->emplace("mean_energy_error", error / num_points);
      stats->emplace("reprojection_error", reprojection_error);
      stats->emplace("mean_reprojection_error",
                     reprojection_error / num_points);
    }

    if (print_info) {
      std::cout << "==================================" << std::endl;

      for (size_t i = 0; i < vio_dataset->get_num_cams(); i++) {
        std::cout << "intrinsics " << i << ": "
                  << calib_opt->calib->intrinsics[i].getParam().transpose()
                  << std::endl;
        std::cout << "T_i_c" << i << ":\n"
                  << calib_opt->calib->T_i_c[i].matrix() << std::endl;
      }

      std::cout << "Current error: " << error << " num_points " << num_points
                << " mean_error " << error / num_points
                << " reprojection_error " << reprojection_error
                << " mean reprojection " << reprojection_error / num_points
                << " opt_time "
                << std::chrono::duration_cast<std::chrono::milliseconds>(
                       finish - start)
                       .count()
                << "ms." << std::endl;

      if (converged) std::cout << "Optimization Converged !!" << std::endl;

      std::cout << "==================================" << std::endl;
    }

    if (show_gui) {
      computeProjections();
    }
  }

  return converged;
}

bool CamCalib::saveCalib(const std::string &folder) const {
  if (!hasCalib()) return false;
  const Calibration<double> &calib = *calib_opt->calib;
  return saveCalibFiles(folder, calib, save_yaml_ ? calibToYaml(calib) : "");
}

bool CamCalib::recordCamTopics(const std::string &folder) const {
  // WHY: calibration.json does not say which image topics it was made from,
  // and the dataset stamp says only who detected corners last. The IMU stage
  // reads this file to refuse the calibration of another camera.
  if (cam_topics_.empty()) return true;
  return replaceFile(folder + CALIB_TOPICS_FILE, [this](std::ofstream &os) {
    for (const std::string &topic : cam_topics_) os << topic << '\n';
  });
}

bool CamCalib::hasCorners() const { return !calib_corners.empty(); }

std::string CamCalib::datasetStamp() const {
  BASALT_ASSERT(vio_dataset);

  // The file whose rewrite marks a new dataset: data.csv for EuRoC (the
  // stills converter writes the same timestamps for every dataset), the bag
  // itself otherwise.
  std::string key_file = dataset_path;
  if (dataset_type == "euroc") key_file = dataset_path + "/mav0/cam0/data.csv";

  std::error_code ec;
  const std::string canonical = fs::weakly_canonical(dataset_path, ec).string();
  const auto mtime = fs::last_write_time(key_file, ec);
  const auto size = fs::is_regular_file(key_file, ec) ? fs::file_size(key_file, ec)
                                                       : 0;

  std::ostringstream os;
  os << "dataset_path=" << canonical << '\n'
     << "dataset_type=" << dataset_type << '\n'
     << "key_file_mtime=" << mtime.time_since_epoch().count() << '\n'
     << "key_file_size=" << size << '\n'
     << "num_cams=" << vio_dataset->get_num_cams() << '\n'
     << "num_frames=" << vio_dataset->get_image_timestamps().size() << '\n'
     << "skip_images=" << skip_images << '\n'
     << "aprilgrid=" << april_grid.getTagCols() << 'x'
     << april_grid.getTagRows() << ','
     << april_grid.aprilgrid_corner_pos_3d[2][0] << ','
     << april_grid.aprilgrid_corner_pos_3d.back()[0] << ','
     << april_grid.aprilgrid_corner_pos_3d.back()[1] << '\n';
  // WHY: two topics of one bag can have the same camera and frame counts,
  // so without this line the corner cache of one camera was accepted for
  // another. Written only with --cam-topics, so older caches stay valid.
  if (!cam_topics_.empty()) {
    os << "cam_topics=";
    for (const std::string &topic : cam_topics_) os << topic << ' ';
    os << '\n';
  }
  return os.str();
}

bool CamCalib::hasEnoughFrames(size_t cam_id) const {
  const size_t used = countUsedFrames(cam_id);
  if (used >= MIN_USED_FRAMES_PER_CAM) return true;
  std::cerr << "ERROR: camera " << cam_id << " has " << used
            << " usable frame(s) (at least " << MIN_CORNERS
            << " corners and an initial pose); at least "
            << MIN_USED_FRAMES_PER_CAM << " are needed" << std::endl;
  return false;
}

size_t CamCalib::countUsedFrames(size_t cam_id) const {
  BASALT_ASSERT(calib_opt);
  BASALT_ASSERT(vio_dataset);

  size_t used = 0;
  for (const int64_t t_ns : vio_dataset->get_image_timestamps()) {
    const auto it = calib_corners.find(TimeCamId(t_ns, cam_id));
    if (it != calib_corners.end() &&
        it->second.corner_ids.size() >= MIN_CORNERS &&
        calib_opt->hasPose(t_ns) &&
        rejection_.frames.count(TimeCamId(t_ns, cam_id)) == 0) {
      used++;
    }
  }
  return used;
}

size_t CamCalib::countUsableFrames(size_t cam_id) const {
  BASALT_ASSERT(vio_dataset);

  size_t usable = 0;
  for (const int64_t t_ns : vio_dataset->get_image_timestamps()) {
    const auto it = calib_corners.find(TimeCamId(t_ns, cam_id));
    if (it != calib_corners.end() &&
        it->second.corner_ids.size() >= MIN_CORNERS &&
        holdout_frames_.count(t_ns) == 0) {
      usable++;
    }
  }
  return usable;
}

bool CamCalib::addFrameFromPoses(int64_t t_ns, const CalibInitPoseMap &poses) {
  // Same rule as initOptimization: the camera with the most inliers gives
  // the initial pose, and the frame needs MIN_CORNERS.
  const size_t num_cams = calib_opt->calib->T_i_c.size();
  int max_inliers = -1;
  size_t best_cam = 0;
  for (size_t cam_id = 0; cam_id < num_cams; cam_id++) {
    const auto it = poses.find(TimeCamId(t_ns, cam_id));
    if (it != poses.end() &&
        static_cast<int>(it->second.num_inliers) > max_inliers) {
      max_inliers = static_cast<int>(it->second.num_inliers);
      best_cam = cam_id;
    }
  }
  if (max_inliers < static_cast<int>(MIN_CORNERS)) return false;

  calib_opt->addPoseMeasurement(
      t_ns, poses.at(TimeCamId(t_ns, best_cam)).T_a_c *
                calib_opt->calib->T_i_c[best_cam].inverse());
  for (size_t cam_id = 0; cam_id < num_cams; cam_id++) {
    const auto cc_it = calib_corners.find(TimeCamId(t_ns, cam_id));
    if (cc_it == calib_corners.end() ||
        cc_it->second.corner_ids.size() < MIN_CORNERS) {
      continue;
    }
    calib_opt->addAprilgridMeasurement(t_ns, cam_id, cc_it->second.corners,
                                       cc_it->second.corner_ids);
  }
  return true;
}

size_t CamCalib::readmitFrames() {
  BASALT_ASSERT(calib_opt && vio_dataset);
  CalibInitPoseMap poses;
  CalibHelper::initCamPoses(calib_opt->calib,
                            april_grid.aprilgrid_corner_pos_3d, calib_corners,
                            poses);
  size_t added = 0;
  for (const int64_t t_ns : vio_dataset->get_image_timestamps()) {
    if (holdout_frames_.count(t_ns) > 0 || calib_opt->hasPose(t_ns)) continue;
    if (addFrameFromPoses(t_ns, poses)) added++;
  }
  std::cout << "Frames added after the first solve: " << added << std::endl;
  if (added == 0) return 0;
  // NOTE: the held-out fit then takes its first poses from the solved lens
  // too. With nothing added the first-guess poses stay, so the run is the
  // same as one without the option.
  calib_init_poses = std::move(poses);
  first_guess_view_.clear();
  calib_opt->init();
  return added;
}

void CamCalib::redrawFirstGuess() {
  if (!hasCalib() || calib_corners.empty()) return;
  BASALT_ASSERT(calib_opt->calib->intrinsics.size() ==
                vio_dataset->get_num_cams());
  CalibInitPoseMap poses;
  try {
    CalibHelper::initCamPoses(calib_opt->calib,
                              april_grid.aprilgrid_corner_pos_3d,
                              calib_corners, poses);
  } catch (const std::exception &e) {
    std::cerr << "WARNING: first-guess marks not redrawn: " << e.what()
              << std::endl;
    return;
  }
  // WHY: init_cam_extr and init_opt pick their frames and starting poses
  // from calib_init_poses, so a press after the run must still find the
  // poses the run started from. These are only drawn.
  first_guess_view_ = std::move(poses);
}

bool CamCalib::readmitAndResolve(int max_iterations, bool &converged,
                                 std::vector<size_t> &used_frames) {
  frames_readmitted_ = 0;
  if (!readmit_frames_) return true;
  if (stoppedByCancel()) return false;
  frames_readmitted_ = readmitFrames();
  if (frames_readmitted_ == 0) return true;
  if (!solveToConvergence(max_iterations, converged)) return false;
  for (size_t c = 0; c < used_frames.size(); c++) {
    used_frames[c] = countUsedFrames(c);
  }
  return true;
}

void CamCalib::countUsableFramesPerCamera(size_t num_cams) {
  frames_usable_.assign(num_cams, 0);
  for (size_t c = 0; c < num_cams; c++) {
    frames_usable_[c] = countUsableFrames(c);
  }
}

namespace {

/// @brief Mean, RMS, median and 90th percentile of per-corner errors, as a
/// JSON object. An empty set gives a count of 0 and null values.
std::string errorStatsJson(std::vector<double> errors) {
  std::ostringstream os;
  if (errors.empty()) {
    os << "{\"corners\": 0, \"mean_px\": null, \"rms_px\": null, "
          "\"median_px\": null, \"p90_px\": null}";
    return os.str();
  }
  std::sort(errors.begin(), errors.end());
  double sum = 0.0;
  double sum_sq = 0.0;
  for (const double e : errors) {
    sum += e;
    sum_sq += e * e;
  }
  const double n = static_cast<double>(errors.size());
  const size_t last = errors.size() - 1;
  const double median = errors[last / 2];
  const double p90 = errors[static_cast<size_t>(0.9 * static_cast<double>(last))];
  BASALT_ASSERT(median <= p90);
  os.precision(6);
  os << std::fixed << "{\"corners\": " << errors.size()
     << ", \"mean_px\": " << sum / n << ", \"rms_px\": " << std::sqrt(sum_sq / n)
     << ", \"median_px\": " << median << ", \"p90_px\": " << p90 << "}";
  return os.str();
}

}  // namespace

void CamCalib::keepTrainPoses() {
  BASALT_ASSERT(calib_opt && vio_dataset);
  saved_poses_.clear();
  for (const int64_t t_ns : vio_dataset->get_image_timestamps()) {
    if (calib_opt->hasPose(t_ns)) {
      BASALT_ASSERT(holdout_frames_.count(t_ns) == 0);
      saved_poses_[t_ns] = calib_opt->getT_w_i(t_ns);
    }
  }
}

size_t CamCalib::addHoldoutFrames() {
  BASALT_ASSERT(calib_opt);
  const size_t num_cams = calib_opt->calib->T_i_c.size();
  holdout_frames_usable_ = 0;
  size_t added = 0;
  std::vector<int64_t> missed;
  for (const int64_t t_ns : holdout_frames_) {
    bool enough = false;
    for (size_t c = 0; c < num_cams && !enough; c++) {
      const auto it = calib_corners.find(TimeCamId(t_ns, c));
      enough = it != calib_corners.end() &&
               it->second.corner_ids.size() >= MIN_CORNERS;
    }
    if (!enough) continue;
    holdout_frames_usable_++;
    if (addFrameFromPoses(t_ns, calib_init_poses)) {
      added++;
    } else {
      missed.push_back(t_ns);
    }
  }
  if (missed.empty()) return added;

  // WHY: a held-out frame without a first pose drops out of the held-out
  // error, which then reads low for a run that lost frames. The lens is
  // solved and stays fixed in this fit, so its poses are tried first.
  CalibCornerMap missed_corners;
  for (const int64_t t_ns : missed) {
    for (size_t c = 0; c < num_cams; c++) {
      const auto it = calib_corners.find(TimeCamId(t_ns, c));
      if (it == calib_corners.end()) continue;
      missed_corners.emplace(it->first, it->second);
    }
  }
  CalibInitPoseMap poses;
  CalibHelper::initCamPoses(calib_opt->calib,
                            april_grid.aprilgrid_corner_pos_3d, missed_corners,
                            poses);
  for (const int64_t t_ns : missed) {
    if (addFrameFromPoses(t_ns, poses)) added++;
  }
  return added;
}

bool CamCalib::fitHoldoutPoses(int max_iterations) {
  BASALT_ASSERT(max_iterations > 0);
  BASALT_ASSERT(calib_opt && vio_dataset);

  holdout_frames_fitted_ = addHoldoutFrames();
  std::cout << "Held-out frames: " << holdout_frames_fitted_ << " of "
            << holdout_frames_usable_ << " usable" << std::endl;
  if (holdout_frames_fitted_ == 0) return true;

  calib_opt->init();

  // WHY: intrinsics and the transforms between the cameras stay fixed, so
  // the error of a held-out frame was not available to the solve. With the
  // transforms free a stereo pair refitted its baseline to the held-out
  // frames and their error read better than the saved rig gives.
  const bool opt_intr_before = solver_opts_.opt_intr;
  solver_opts_.opt_intr = false;
  calib_opt->setFixExtrinsics(true);
  bool converged = false;
  bool finite_cost = true;
  for (int it = 0; it < max_iterations && !converged && finite_cost; it++) {
    std::map<std::string, double> stats;
    converged = optimizeWithParam(false, &stats);
    const auto cost = stats.find("energy_error");
    finite_cost = cost != stats.end() && std::isfinite(cost->second);
  }
  solver_opts_.opt_intr = opt_intr_before;
  calib_opt->setFixExtrinsics(false);
  // WHY: with a non-finite cost the solver changes nothing, so the loop ran
  // to the iteration cap for no result. Stop at once and report it.
  if (!finite_cost) {
    std::cerr << "ERROR: held-out pose fit cost is not finite" << std::endl;
    return false;
  }
  if (!converged) {
    std::cerr << "WARNING: held-out pose fit did not converge in "
              << max_iterations << " iterations" << std::endl;
  }
  return converged;
}

bool CamCalib::applyRadtan8Preset() {
  BASALT_ASSERT(hasCalib());
  const std::vector<int> &high_terms = radtan8HighTerms();
  for (size_t i = 0; i < calib_opt->calib->intrinsics.size(); i++) {
    const auto &cam = calib_opt->calib->intrinsics[i];
    if (cam.getName() != "pinhole-radtan8") {
      std::cerr << "ERROR: --radtan8-terms 4 needs pinhole-radtan8, camera "
                << i << " is " << cam.getName() << std::endl;
      return false;
    }
    const auto p = cam.getParam();
    BASALT_ASSERT(p.size() == RADTAN8_PARAM_COUNT);
    for (const int k : high_terms) {
      // WHY: a fixed term keeps its value, so it has to be zero already for
      // the result to be a four-term model.
      if (p[k] != 0.0) {
        std::cerr << "ERROR: camera " << i << " starts with a non-zero "
                  << "higher-order term; cannot fix it at zero" << std::endl;
        return false;
      }
    }
    if (!calib_opt->setFixedIntrinsics(i, high_terms)) {
      std::cerr << "ERROR: cannot fix k3 to k6 of camera " << i << std::endl;
      return false;
    }
  }
  std::cout << "radtan8 terms: 4 (k1, k2, p1, p2); k3 to k6 fixed at 0"
            << std::endl;
  return true;
}

namespace {

/// @brief Copy the corners of one frame without the rejected ones.
/// @param rejected indices into cd.corners, ascending.
void keepCorners(const CalibCornerData &cd, const std::vector<size_t> &rejected,
                 Eigen::aligned_vector<Eigen::Vector2d> &corners,
                 std::vector<int> &ids) {
  size_t next = 0;
  for (size_t k = 0; k < cd.corners.size(); k++) {
    if (next < rejected.size() && rejected[next] == k) {
      next++;
      continue;
    }
    corners.emplace_back(cd.corners[k]);
    ids.emplace_back(cd.corner_ids[k]);
  }
  BASALT_ASSERT(next == rejected.size());
}

}  // namespace

bool CamCalib::solveToConvergence(int max_iterations, bool &converged) {
  BASALT_ASSERT(max_iterations > 0);
  converged = false;
  for (int it = 0; it < max_iterations && !converged; it++) {
    if (stoppedByCancel()) return false;
    std::map<std::string, double> stats;
    converged = optimizeWithParam(true, &stats);
    stop_rule_ = calib_opt->lastStopRule();
    stop_lambda_ = calib_opt->lastStopLambda();
    // WHY: the solver leaves the state unchanged when the cost is not
    // finite, so a later finite check passed and the untouched initial
    // guess was saved as if it were a calibration. Fail before saving.
    const auto cost = stats.find("energy_error");
    if (cost == stats.end() || !std::isfinite(cost->second)) {
      std::cerr << "ERROR: optimisation cost is not finite; nothing saved"
                << std::endl;
      return false;
    }
    last_cost_ = cost->second;
    last_cost_corners_ = stats.at("num_points");
  }
  return true;
}

CamCalib::SolveState CamCalib::solveState() const {
  BASALT_ASSERT(hasCalib() && vio_dataset);
  SolveState state{*calib_opt->calib, {},         stop_rule_,
                   stop_lambda_,      last_cost_, last_cost_corners_,
                   calib_opt->damping()};
  for (const int64_t t_ns : vio_dataset->get_image_timestamps()) {
    if (calib_opt->hasPose(t_ns)) state.poses[t_ns] = calib_opt->getT_w_i(t_ns);
  }
  BASALT_ASSERT(!state.poses.empty());
  return state;
}

void CamCalib::restoreSolveState(const SolveState &state) {
  BASALT_ASSERT(hasCalib());
  BASALT_ASSERT(state.calib.intrinsics.size() ==
                calib_opt->calib->intrinsics.size());
  *calib_opt->calib = state.calib;
  for (const auto &kv : state.poses) {
    BASALT_ASSERT(calib_opt->hasPose(kv.first));
    calib_opt->addPoseMeasurement(kv.first, kv.second);
  }
  stop_rule_ = state.stop_rule;
  stop_lambda_ = state.stop_lambda;
  last_cost_ = state.cost;
  last_cost_corners_ = state.corners;
  calib_opt->setDamping(state.damping);
  calib_opt->init();
}

bool CamCalib::solvesEightRadtanTerms() const {
  BASALT_ASSERT(hasCalib());
  if (radtan8_terms_ != 8) return false;
  for (const auto &cam : calib_opt->calib->intrinsics) {
    if (cam.getName() != "pinhole-radtan8") return false;
  }
  return true;
}

bool CamCalib::retryRadtan8InTwoStages(int max_iterations,
                                       const SolveState &start,
                                       bool &converged) {
  BASALT_ASSERT(solvesEightRadtanTerms());
  BASALT_ASSERT(!converged);
  const SolveState plain = solveState();
  const size_t num_cams = calib_opt->calib->intrinsics.size();
  std::cout << "Eight-term solve did not converge: solving again with k3 to "
               "k6 held at their start values, then free"
            << std::endl;
  // WHY: the damping goes back to its start value with the rest. The solve
  // that failed leaves it at its cap, where no step of the retry can move.
  restoreSolveState(start);
  for (size_t i = 0; i < num_cams; i++) {
    // Cannot fail: i is a camera and the model has these four terms.
    (void)calib_opt->setFixedIntrinsics(i, radtan8HighTerms());
  }
  bool stage_converged = false;
  bool finite = solveToConvergence(max_iterations, stage_converged);
  for (size_t i = 0; i < num_cams; i++) {
    // Cannot fail: i is a camera and the list is empty.
    (void)calib_opt->setFixedIntrinsics(i, {});
  }
  calib_opt->setDamping(start.damping);
  stage_converged = false;
  finite = finite && solveToConvergence(max_iterations, stage_converged);
  // solveToConvergence has reported the cancel.
  if (cancelRequested()) return false;

  // WHY: the cost sums only corners that project, so a lower cost over
  // fewer corners is not a better fit.
  const bool keep = finite && last_cost_corners_ >= plain.corners &&
                    last_cost_ < plain.cost;
  radtan8_two_stage_ = keep ? TwoStage::KEPT : TwoStage::NOT_KEPT;
  if (keep) {
    converged = stage_converged;
  } else {
    restoreSolveState(plain);
  }
  std::cout << "Two-stage solve " << (keep ? "kept" : "not kept")
            << (!finite ? ": its cost was not finite, first result stays"
                        : stage_converged ? ": converged" : ": not converged")
            << std::endl;
  return true;
}

bool CamCalib::solveWithRadtan8Retry(int max_iterations, bool &converged) {
  BASALT_ASSERT(hasCalib());
  BASALT_ASSERT(max_iterations > 0);
  radtan8_two_stage_ = TwoStage::NOT_TRIED;
  const bool may_retry = solvesEightRadtanTerms();
  const SolveState start = may_retry ? solveState() : SolveState();
  if (!solveToConvergence(max_iterations, converged)) return false;
  if (!may_retry || converged) return true;
  return retryRadtan8InTwoStages(max_iterations, start, converged);
}

std::map<TimeCamId, std::vector<double>> CamCalib::scoreTrainingCorners() {
  BASALT_ASSERT(calib_opt);
  const auto &grid = april_grid.aprilgrid_corner_pos_3d;
  const double nan = std::numeric_limits<double>::quiet_NaN();

  std::map<TimeCamId, std::vector<double>> errors;
  for (const TimeCamId &tcid : reject_frames_) {
    const CalibCornerData &cd = calib_corners.at(tcid);
    const auto dropped = dropped_poses_.find(tcid.frame_id);
    const Sophus::SE3d T_w_i = dropped != dropped_poses_.end()
                                   ? dropped->second
                                   : calib_opt->getT_w_i(tcid.frame_id);
    const Sophus::SE3d T_c_w =
        (T_w_i * calib_opt->calib->T_i_c[tcid.cam_id]).inverse();

    std::vector<double> &frame_errors = errors[tcid];
    frame_errors.reserve(cd.corners.size());
    for (size_t k = 0; k < cd.corners.size(); k++) {
      const size_t id = static_cast<size_t>(cd.corner_ids[k]);
      BASALT_ASSERT(id < grid.size());
      Eigen::Vector2d proj;
      const Eigen::Vector4d p_c = T_c_w * grid[id];
      const bool ok =
          calib_opt->calib->intrinsics[tcid.cam_id].project(p_c, proj);
      frame_errors.emplace_back(ok ? (cd.corners[k] - proj).norm() : nan);
    }
  }
  return errors;
}

CornerRejection CamCalib::selectRejection(
    const std::map<TimeCamId, std::vector<double>> &errors_px) const {
  const size_t num_cams = calib_opt->calib->intrinsics.size();
  BASALT_ASSERT(calib_opt->calib->resolution.size() == num_cams);

  CornerRejection all;
  for (size_t c = 0; c < num_cams; c++) {
    CornerRejectRule rule;
    rule.threshold_px = scaledRejectThreshold(
        reject_px_at_800_, calib_opt->calib->resolution[c][1]);
    rule.min_kept = MIN_CORNERS;

    std::map<TimeCamId, std::vector<double>> cam_errors;
    for (const auto &kv : errors_px) {
      if (kv.first.cam_id == c) cam_errors.emplace(kv);
    }
    CornerRejection r = selectRejectedCorners(cam_errors, rule);
    all.corners.insert(r.corners.begin(), r.corners.end());
    all.frames.insert(r.frames.begin(), r.frames.end());
  }
  return all;
}

void CamCalib::applyRejection() {
  // A timestamp keeps its pose while any of its cameras has measurements.
  std::set<int64_t> solved;
  for (const TimeCamId &tcid : reject_frames_) {
    if (rejection_.frames.count(tcid) == 0) solved.insert(tcid.frame_id);
  }
  for (const TimeCamId &tcid : reject_frames_) {
    const int64_t t_ns = tcid.frame_id;
    const bool in_solve = solved.count(t_ns) > 0;
    // WHY: a pose with no measurement has an all-zero block in the normal
    // equations, so it is taken out of the solve. Its value is kept, so the
    // frame can still be scored and can return.
    if (!in_solve && calib_opt->hasPose(t_ns)) {
      dropped_poses_[t_ns] = calib_opt->getT_w_i(t_ns);
      (void)calib_opt->erasePose(t_ns);  // hasPose was checked above
    } else if (in_solve && !calib_opt->hasPose(t_ns)) {
      calib_opt->addPoseMeasurement(t_ns, dropped_poses_.at(t_ns));
      dropped_poses_.erase(t_ns);
    }
  }

  calib_opt->clearAprilgridMeasurements();
  for (const TimeCamId &tcid : reject_frames_) {
    if (rejection_.frames.count(tcid) > 0) continue;
    const CalibCornerData &cd = calib_corners.at(tcid);
    const auto it = rejection_.corners.find(tcid);
    if (it == rejection_.corners.end()) {
      calib_opt->addAprilgridMeasurement(tcid.frame_id, tcid.cam_id, cd.corners,
                                         cd.corner_ids);
      continue;
    }
    Eigen::aligned_vector<Eigen::Vector2d> corners;
    std::vector<int> ids;
    keepCorners(cd, it->second, corners, ids);
    calib_opt->addAprilgridMeasurement(tcid.frame_id, tcid.cam_id, corners,
                                       ids);
  }
  calib_opt->init();
}

bool CamCalib::rejectAndRefit(int max_iterations, bool &converged) {
  constexpr int MAX_PASSES = 6;
  BASALT_ASSERT(reject_px_at_800_ > 0);
  BASALT_ASSERT(calib_opt && vio_dataset);

  // The frames in the solve, in a fixed order.
  reject_frames_.clear();
  for (const auto &kv : calib_corners) {
    if (kv.second.corner_ids.size() >= MIN_CORNERS &&
        calib_opt->hasPose(kv.first.frame_id) &&
        holdout_frames_.count(kv.first.frame_id) == 0) {
      reject_frames_.emplace_back(kv.first);
    }
  }
  std::sort(reject_frames_.begin(), reject_frames_.end());

  const auto score = [this]() { return selectRejection(scoreTrainingCorners()); };
  const auto refit = [this, max_iterations, &converged](int pass) {
    applyRejection();
    size_t num_corners = 0;
    for (const auto &kv : rejection_.corners) num_corners += kv.second.size();
    std::cout << "Reject pass " << pass + 1 << ": " << num_corners
              << " corners rejected in " << rejection_.corners.size()
              << " frames, " << rejection_.frames.size() << " frames dropped"
              << std::endl;

    for (size_t c = 0; c < calib_opt->calib->intrinsics.size(); c++) {
      const size_t used = countUsedFrames(c);
      if (used < MIN_USED_FRAMES_PER_CAM) {
        std::cerr << "ERROR: rejection leaves camera " << c << " with "
                  << used << " frame(s); at least "
                  << MIN_USED_FRAMES_PER_CAM << " are needed" << std::endl;
        return false;
      }
    }
    return solveToConvergence(max_iterations, converged);
  };
  const RejectPassResult res =
      runRejectPasses(MAX_PASSES, rejection_, score, refit);
  reject_passes_ = res.refits;
  reject_stable_ = res.stable;
  if (!res.ok) return false;
  std::cout << "Rejection " << (reject_stable_ ? "stable" : "not stable")
            << " after " << reject_passes_ << " refit(s)" << std::endl;
  if (!reject_stable_) {
    std::cerr << "WARNING: rejected corners still changing after "
              << MAX_PASSES << " passes; results saved anyway" << std::endl;
  }
  return true;
}

int CamCalib::runHeadless(int max_iterations) {
  bool saved = false;
  const int exit_code = runStages(max_iterations, saved);
  std::error_code ec;
  if (exit_code == 1 && !saved &&
      fs::exists(cache_path + "calibration.json", ec)) {
    // WHY: run_status.json of the earlier run stays as well and still reads as
    // a good run, so this has to be said.
    std::cerr << "WARNING: this run failed; the calibration.json and "
              << CAMERA_STATUS_FILE << " in " << cache_path
              << " are from an earlier run and were kept" << std::endl;
  }
  return exit_code;
}

bool CamCalib::stoppedByCancel() const {
  if (!cancelRequested()) return false;
  std::cerr << "Cancelled; nothing saved" << std::endl;
  return true;
}

int CamCalib::runStages(int max_iterations, bool &saved) {
  BASALT_ASSERT(max_iterations > 0);
  BASALT_ASSERT(!show_gui || blocking_detect_);

  constexpr size_t MIN_FRAMES = 2;

  const std::string stamp_path =
      cache_path + cache_dataset_name + "_dataset_stamp.txt";

  // Checked here as well as by the save, which comes after the whole solve.
  if (!resultFolderIsWritable(cache_path)) return 1;

  // NOTE: the calibration.json of an earlier run is not read, so it cannot
  // become the starting point of this one.
  loadDataset();
  if (!vio_dataset) return 1;
  if (vio_dataset->get_image_timestamps().size() < MIN_FRAMES) {
    std::cerr << "ERROR: dataset has "
              << vio_dataset->get_image_timestamps().size()
              << " frame(s); at least " << MIN_FRAMES << " are needed: "
              << dataset_path << std::endl;
    return 1;
  }

  // WHY: every stills dataset gets the same synthetic timestamps, so corners
  // or poses cached in --result-path by another dataset matched by timestamp
  // and were reused silently, giving wrong intrinsics with exit 0.
  if ((!calib_corners.empty() || !calib_init_poses.empty()) &&
      !cacheStampMatches()) {
    std::cerr << "ERROR: " << cache_path
              << " holds cached corners or poses from another dataset, or "
                 "without "
              << stamp_path
              << ". Use a fresh --result-path, or copy the stamp file with "
                 "the corner cache."
              << std::endl;
    return 1;
  }

  if (calib_corners.empty()) detectCorners();
  if (stoppedByCancel()) return 1;
  if (!writeDatasetStamp(true)) return 1;
  if (corners_ready_observer_) corners_ready_observer_();

  size_t frames_with_corners = 0;
  for (const auto &kv : calib_corners) {
    if (!kv.second.corner_ids.empty()) frames_with_corners++;
  }
  if (frames_with_corners == 0) {
    std::cerr << "ERROR: no AprilGrid corners detected in any image"
              << std::endl;
    return 1;
  }

  initCamIntrinsics();
  if (!calib_opt || !calib_opt->calibInitialized()) {
    std::cerr << "ERROR: intrinsics initialisation failed" << std::endl;
    return 1;
  }
  // WHY: resetCalib silently substitutes a default model for an unknown
  // name (fov, typos), which then calibrated and exited 0.
  if (!camTypesAreKnown()) return 1;
  for (size_t i = 0; i < calib_opt->calib->intrinsics.size(); i++) {
    const auto p = calib_opt->calib->intrinsics[i].getParam();
    if (!(p[0] > 0 && p[1] > 0)) {
      std::cerr << "ERROR: camera " << i << " has no initial intrinsics"
                << std::endl;
      return 1;
    }
  }

  if (radtan8_terms_ == 4 && !applyRadtan8Preset()) return 1;
  if (stoppedByCancel()) return 1;

  initCamPoses();
  if (calib_init_poses.empty()) {
    std::cerr << "ERROR: no initial camera poses" << std::endl;
    return 1;
  }

  if (!initCamExtrinsics()) {
    std::cerr << "ERROR: camera extrinsics could not be initialised"
              << std::endl;
    return 1;
  }
  // NOTE: rejection state is per run; the report and the frame count read
  // rejection_, so it must not carry over from an earlier call.
  rejection_ = CornerRejection();
  dropped_poses_.clear();
  initOptimization();

  // WHY: with no usable frame the solver sees an empty system, reports
  // converged on the first step and the initial guess was saved with exit 0.
  std::vector<size_t> used_frames(calib_opt->calib->intrinsics.size(), 0);
  for (size_t c = 0; c < used_frames.size(); c++) {
    used_frames[c] = countUsedFrames(c);
    if (!hasEnoughFrames(c)) return 1;
  }

  // WHY: from a start with no distortion the eight-term solve cannot tell k1
  // from k4, k2 from k5 or k3 from k6, their columns being opposite, and on
  // some sets it stalls at the damping cap with a poor fit. Holding k3 to k6
  // for a first solve gives the second one a start that tells them apart.
  bool converged = false;
  if (!solveWithRadtan8Retry(max_iterations, converged)) return 1;
  if (!readmitAndResolve(max_iterations, converged, used_frames)) return 1;
  if (reject_px_at_800_ > 0) {
    if (!rejectAndRefit(max_iterations, converged)) return 1;
    for (size_t c = 0; c < used_frames.size(); c++) {
      used_frames[c] = countUsedFrames(c);
    }
  }
  if (stoppedByCancel()) return 1;
  countUsableFramesPerCamera(used_frames.size());
  if (!converged) {
    std::cerr << "WARNING: optimiser did not converge in " << max_iterations
              << " iterations; results saved anyway" << std::endl;
  }

  for (size_t i = 0; i < calib_opt->calib->intrinsics.size(); i++) {
    if (!calib_opt->calib->intrinsics[i].getParam().allFinite() ||
        !calib_opt->calib->T_i_c[i].matrix().allFinite()) {
      std::cerr << "ERROR: camera " << i
                << " calibration is not finite; nothing saved" << std::endl;
      return 1;
    }
  }

  if (stoppedByCancel()) return 1;
  return saveRun(max_iterations, converged, used_frames, saved);
}

int CamCalib::saveRun(int max_iterations, bool converged,
                      const std::vector<size_t> &used_frames, bool &saved) {
  BASALT_ASSERT(hasCalib());
  BASALT_ASSERT(used_frames.size() == calib_opt->calib->intrinsics.size());
  RunFolder run(cache_path, "camera");
  if (!run.create(std::time(nullptr))) return 1;

  computeProjections();
  if (!saveCalib(run.path()) || !recordCamTopics(run.path())) return 1;

  // The saved calibration comes from the training frames only. The held-out
  // pose fit below runs after it is written, so it cannot change the result.
  bool holdout_converged = true;
  if (holdout_every_ > 0) {
    saved_calib_.reset(new Calibration<double>(*calib_opt->calib));
    const std::map<TimeCamId, ProjectedCornerData> train_projections =
        reprojected_corners;
    keepTrainPoses();
    holdout_converged = fitHoldoutPoses(max_iterations);
    computeProjections();
    // WHY: the held-out fit is one solve over all frames, so the training
    // poses still move a little. The training frames are reported with the
    // poses that were saved.
    for (const auto &kv : train_projections) {
      if (holdout_frames_.count(kv.first.frame_id) == 0) {
        reprojected_corners[kv.first] = kv.second;
      }
    }
  }
  if (!writeReprojectionReport(run.path() + REPORT_FILE)) return 1;

  // Exit 2 also covers a rejected set that never settled.
  const bool settled = reject_px_at_800_ <= 0 || reject_stable_;
  const int exit_code = (converged && settled) ? 0 : 2;
  const bool status_written = replaceFile(
      run.path() + CAMERA_STATUS_FILE, [&](std::ofstream &os) {
        os << runStatusJson(exit_code, converged, holdout_converged,
                            used_frames);
      });
  if (!status_written) return 1;

  const bool copied =
      run.finish({CALIB_TOPICS_FILE, CAMERA_STATUS_FILE, IMU_STATUS_FILE});
  saved = run.isKept();
  if (!copied) return 1;
  std::cout << "Per-image reprojection report: " << cache_path << REPORT_FILE
            << std::endl;
  return exit_code;
}

std::string CamCalib::runStatusJson(
    int exit_code, bool converged, bool holdout_converged,
    const std::vector<size_t> &used_frames) const {
  std::error_code ec;
  std::ostringstream os;
  os << "{\n  \"exit_code\": " << exit_code
     << ",\n  \"converged\": " << (converged ? "true" : "false")
     << ",\n  \"stop_rule\": \"" << lmStopRuleName(stop_rule_)
     << "\",\n  \"stop_lambda\": " << stop_lambda_
     << ",\n  \"dataset_path\": \""
     << jsonEscaped(fs::weakly_canonical(dataset_path, ec).string())
     << "\",\n  \"frames_used\": [";
  for (size_t c = 0; c < used_frames.size(); c++) {
    os << (c ? ", " : "") << used_frames[c];
  }
  os << "],\n  \"frames_usable\": [";
  for (size_t c = 0; c < frames_usable_.size(); c++) {
    os << (c ? ", " : "") << frames_usable_[c];
  }
  os << "],\n  \"train\": " << errorStatsJson(train_errors_px_);
  // Options that are off leave no field in the status of a default run.
  if (radtan8_terms_ == 4) os << ",\n  \"radtan8_terms\": 4";
  if (radtan8_two_stage_ != TwoStage::NOT_TRIED) {
    os << ",\n  \"radtan8_two_stage\": \""
       << (radtan8_two_stage_ == TwoStage::KEPT ? "kept" : "not_kept") << "\"";
  }
  if (readmit_frames_) {
    os << ",\n  \"frames_readmitted\": " << frames_readmitted_;
  }
  if (reject_px_at_800_ > 0) os << rejectStatusJson();
  if (holdout_every_ > 0) {
    os << ",\n  \"holdout_every\": " << holdout_every_
       << ",\n  \"holdout_converged\": "
       << (holdout_converged ? "true" : "false")
       << ",\n  \"holdout_frames\": " << holdout_frames_usable_
       << ",\n  \"holdout_frames_fitted\": " << holdout_frames_fitted_
       << ",\n  \"holdout\": " << errorStatsJson(holdout_errors_px_);
  }
  os << "\n}\n";
  return os.str();
}

std::string CamCalib::rejectStatusJson() const {
  size_t num_corners = 0;
  for (const auto &kv : rejection_.corners) {
    // A dropped frame is counted as a frame, not by its corners.
    if (rejection_.frames.count(kv.first) == 0) num_corners += kv.second.size();
  }
  std::ostringstream os;
  os << ",\n  \"reject\": {\"px_at_800\": " << reject_px_at_800_
     << ", \"refits\": " << reject_passes_
     << ", \"stable\": " << (reject_stable_ ? "true" : "false")
     << ", \"corners_rejected\": " << num_corners
     << ", \"frames_dropped\": " << rejection_.frames.size() << "}";
  return os.str();
}

namespace {

/// Sum, largest and number of the corner errors of one frame.
struct FrameErrorStats {
  double sum = 0.0;
  double max = 0.0;
  size_t n = 0;

  void add(const FrameErrorStats &o) {
    sum += o.sum;
    n += o.n;
    max = std::max(max, o.max);
  }
};

/// One line of per_image_reprojection.csv.
struct ReportRow {
  TimeCamId tcid;
  size_t num_corners = 0;
  size_t num_rejected = 0;
  FrameErrorStats st;
  bool used = false;
  bool holdout = false;
  bool dropped = false;
};

/// @brief Write one report line.
/// @param with_reject also write the two rejection columns.
void writeReportRow(std::ostream &os, const ReportRow &row, bool with_reject) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const bool has_error = row.st.n > 0;
  os << row.tcid.frame_id << ',' << row.tcid.cam_id << ',' << row.num_corners
     << ',' << row.st.n << ',' << (row.used ? 1 : 0) << ','
     << (has_error ? row.st.sum / static_cast<double>(row.st.n) : nan) << ','
     << (has_error ? row.st.max : nan) << ',' << (row.holdout ? 1 : 0);
  if (with_reject) {
    os << ',' << row.num_rejected << ',' << (row.dropped ? 1 : 0);
  }
  os << '\n';
}

/// @brief Reprojection errors of one frame's corners that projected.
/// @param rejected indices into cc.corners left out of the solve, ascending,
/// or nullptr; those corners are not counted.
/// @param[out] errors_px every counted error is appended.
FrameErrorStats frameErrors(const CalibCornerData &cc,
                            const ProjectedCornerData &rc,
                            const std::vector<size_t> *rejected,
                            std::vector<double> &errors_px) {
  FrameErrorStats st;
  for (size_t k = 0; k < cc.corner_ids.size(); k++) {
    const size_t id = static_cast<size_t>(cc.corner_ids[k]);
    if (id >= rc.corners_proj.size() || !rc.corners_proj_success[id]) continue;
    if (rejected &&
        std::binary_search(rejected->begin(), rejected->end(), k)) {
      continue;
    }
    const double err = (cc.corners[k] - rc.corners_proj[id]).norm();
    st.sum += err;
    st.max = std::max(st.max, err);
    st.n++;
    errors_px.push_back(err);
  }
  return st;
}

/// @brief Print the per-camera totals of the frames used in the solve.
void printCamTotals(const std::vector<FrameErrorStats> &cam_total,
                    const std::vector<size_t> &cam_frames) {
  BASALT_ASSERT(cam_total.size() == cam_frames.size());
  for (size_t c = 0; c < cam_total.size(); c++) {
    const FrameErrorStats &t = cam_total[c];
    const double mean = t.n > 0 ? t.sum / static_cast<double>(t.n) : 0;
    std::cout << "  cam" << c << ": " << cam_frames[c] << " frames, " << t.n
              << " corners, mean " << mean << " px, max " << t.max << " px"
              << std::endl;
  }
}

}  // namespace

bool CamCalib::writeReprojectionReport(const std::string &path) {
  if (!calib_opt || !vio_dataset) {
    std::cerr << "ERROR: no calibration to report" << std::endl;
    return false;
  }
  BASALT_ASSERT(!path.empty());
  BASALT_ASSERT(calib_opt->calib->intrinsics.size() ==
                vio_dataset->get_num_cams());

  std::ofstream os(path);
  if (!os.is_open()) {
    std::cerr << "ERROR: cannot write " << path << std::endl;
    return false;
  }
  // WHY: runs without --reject-px are compared byte for byte with stored
  // results, so the two rejection columns appear only with the option on.
  const bool with_reject = reject_px_at_800_ > 0;
  os << "timestamp_ns,cam_id,num_corners,num_projected,used,mean_px,max_px,"
        "holdout"
     << (with_reject ? ",num_rejected,frame_dropped\n" : "\n");
  train_errors_px_.clear();
  holdout_errors_px_.clear();
  os.precision(6);
  os << std::fixed;

  const size_t num_cams = calib_opt->calib->intrinsics.size();
  std::vector<FrameErrorStats> cam_total(num_cams);
  std::vector<size_t> cam_frames(num_cams, 0);
  for (const int64_t t_ns : vio_dataset->get_image_timestamps()) {
    for (size_t cam_id = 0; cam_id < num_cams; cam_id++) {
      const TimeCamId tcid(t_ns, cam_id);
      const auto cc_it = calib_corners.find(tcid);
      const auto rc_it = reprojected_corners.find(tcid);
      if (cc_it == calib_corners.end() || rc_it == reprojected_corners.end() ||
          cc_it->second.corner_ids.empty()) {
        continue;
      }

      const CalibCornerData &cc = cc_it->second;
      const ProjectedCornerData &rc = rc_it->second;
      const bool has_pose =
          cc.corner_ids.size() >= MIN_CORNERS && calib_opt->hasPose(t_ns);
      ReportRow row;
      row.tcid = tcid;
      row.num_corners = cc.corner_ids.size();
      row.holdout = holdout_frames_.count(t_ns) > 0;
      row.dropped = rejection_.frames.count(tcid) > 0;
      const auto rej_it = rejection_.corners.find(tcid);
      const std::vector<size_t> *rejected =
          rej_it == rejection_.corners.end() ? nullptr : &rej_it->second;
      row.num_rejected = rejected ? rejected->size() : 0;
      // used means the frame took part in the intrinsics solve.
      row.used = has_pose && !row.holdout && !row.dropped;

      // WHY: a frame outside the optimisation has no pose, so its
      // projection used an identity pose and the errors were meaningless.
      if (has_pose && !row.dropped) {
        row.st = frameErrors(cc, rc, rejected,
                             row.holdout ? holdout_errors_px_ : train_errors_px_);
      }
      writeReportRow(os, row, with_reject);

      if (row.st.n > 0 && row.used) {
        cam_total[cam_id].add(row.st);
        cam_frames[cam_id]++;
      }
    }
  }

  os.close();
  if (!os) {
    std::cerr << "ERROR: failed writing " << path << std::endl;
    return false;
  }

  printCamTotals(cam_total, cam_frames);
  return true;
}

}  // namespace basalt
