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
#pragma once

#include <basalt/calibration/aprilgrid.h>
#include <basalt/io/dataset_io.h>
#include <basalt/utils/common_types.h>
#include <basalt/utils/filesystem.h>
#include <basalt/calibration/calibration.hpp>
#include <basalt/utils/assert.h>

#include <tbb/concurrent_unordered_map.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace basalt {

struct CalibCornerData {
  Eigen::aligned_vector<Eigen::Vector2d> corners;
  std::vector<int> corner_ids;
  std::vector<double> radii;  //!< threshold used for maximum displacement
                              //! during sub-pix refinement; Search region is
  //! slightly larger.
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct ProjectedCornerData {
  Eigen::aligned_vector<Eigen::Vector2d> corners_proj;
  std::vector<bool> corners_proj_success;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct CalibInitPoseData {
  Sophus::SE3d T_a_c;
  size_t num_inliers;

  Eigen::aligned_vector<Eigen::Vector2d> reprojected_corners;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

using CalibCornerMap = tbb::concurrent_unordered_map<TimeCamId, CalibCornerData,
                                                     std::hash<TimeCamId>>;

/// @brief Corners stored for one frame and camera, or an empty set when the
/// map holds none for it.
/// @param corners map to look in.
/// @param tcid frame time and camera.
/// @return a reference that stays valid while the map is not cleared.
// WHY: a view drew rejected corners with corners_rejected.at(tcid), which
// throws for a frame present in the detected corners and not in the
// rejected ones.
inline const CalibCornerData& cornersOrEmpty(const CalibCornerMap& corners,
                                             const TimeCamId& tcid) {
  static const CalibCornerData no_corners;
  const auto it = corners.find(tcid);
  return it == corners.end() ? no_corners : it->second;
}

// Using std::unordered_map instead of tbb::concurrent_unordered_map
// to avoid alignment issues with Eigen types in CalibInitPoseData
using CalibInitPoseMap =
    std::unordered_map<TimeCamId, CalibInitPoseData, std::hash<TimeCamId>>;

class CalibHelper {
 public:
  /// @brief Long image side, in pixels, above which detectCorners() warns.
  ///
  /// Measured on one camera only: 2784 x 2436 detects every frame and
  /// 5568 x 4872 does not; the value between them is an assumption.
  static constexpr size_t DETECT_WARN_LONG_SIDE_PX = 4000;
  static_assert(DETECT_WARN_LONG_SIDE_PX > 0, "divisor in detectDownscale");

  /// @brief Whether an image is large enough for the tag detector to miss tags.
  /// @param width Image width in pixels.
  /// @param height Image height in pixels.
  /// @return True when the longer side exceeds DETECT_WARN_LONG_SIDE_PX.
  [[nodiscard]] static bool imageMayLoseTags(size_t width, size_t height) {
    return std::max(width, height) > DETECT_WARN_LONG_SIDE_PX;
  }

  /// @brief Smallest integer downscale that brings the longer side to
  /// DETECT_WARN_LONG_SIDE_PX or less.
  /// @param width Image width in pixels.
  /// @param height Image height in pixels.
  /// @return 1 for an image that needs no downscale, else the factor.
  [[nodiscard]] static size_t detectDownscale(size_t width, size_t height) {
    const size_t long_side = std::max(width, height);
    if (long_side <= DETECT_WARN_LONG_SIDE_PX) return 1;
    return (long_side + DETECT_WARN_LONG_SIDE_PX - 1) / DETECT_WARN_LONG_SIDE_PX;
  }

  static void detectCorners(const VioDatasetPtr& vio_data,
                            const AprilGrid& april_grid,
                            CalibCornerMap& calib_corners,
                            CalibCornerMap& calib_corners_rejected);

  static void initCamPoses(
      const Calibration<double>::Ptr& calib,
      const Eigen::aligned_vector<Eigen::Vector4d>& aprilgrid_corner_pos_3d,
      CalibCornerMap& calib_corners, CalibInitPoseMap& calib_init_poses);

  static bool initializeIntrinsics(
      const Eigen::aligned_vector<Eigen::Vector2d>& corners,
      const std::vector<int>& corner_ids, const AprilGrid& aprilgrid, int cols,
      int rows, Eigen::Vector4d& init_intr);

  static bool initializeIntrinsicsPinhole(
      const std::vector<CalibCornerData*> pinhole_corners,
      const AprilGrid& aprilgrid, int cols, int rows,
      Eigen::Vector4d& init_intr);

 private:
  inline static double square(double x) { return x * x; }

  inline static double hypot(double a, double b) {
    return sqrt(square(a) + square(b));
  }

  /// @param[out] refit_kept optional; true when the refit on the RANSAC
  /// inliers replaced the minimal-sample pose.
  static void computeInitialPose(
      const Calibration<double>::Ptr& calib, size_t cam_id,
      const Eigen::aligned_vector<Eigen::Vector4d>& aprilgrid_corner_pos_3d,
      const basalt::CalibCornerData& cd, basalt::CalibInitPoseData& cp,
      bool* refit_kept = nullptr);

  static size_t computeReprojectionError(
      const UnifiedCamera<double>& cam_calib,
      const Eigen::aligned_vector<Eigen::Vector2d>& corners,
      const std::vector<int>& corner_ids,
      const Eigen::aligned_vector<Eigen::Vector4d>& aprilgrid_corner_pos_3d,
      const Sophus::SE3d& T_target_camera, double& error);
};

/// @brief Image size of each camera, from the first frame that has an image
/// for every camera.
/// @param dataset dataset to read.
/// @param[out] sizes width and height per camera. Without such a frame, the
/// first image of each camera, or zero for a camera without images.
/// @return false when no frame has an image for every camera.
[[nodiscard]] bool cameraImageSizes(
    VioDataset& dataset, Eigen::aligned_vector<Eigen::Vector2i>& sizes);

/// File beside calibration.json with the --cam-topics it was made from, one per
/// line in camera order. Missing when the option was not given.
inline constexpr const char* CALIB_TOPICS_FILE = "calibration_cam_topics.txt";

/// @brief Compare the --cam-topics of a saved calibration with those in use.
/// @param folder folder of calibration.json, ending in a separator.
/// @param topics --cam-topics in use, in camera order; empty when not given.
/// @return false, after printing an error, when CALIB_TOPICS_FILE lists other
/// topics or another order. True when there is no record.
[[nodiscard]] bool calibTopicsMatch(const std::string& folder,
                                    const std::vector<std::string>& topics);

/// @brief Compare the image sizes of a calibration with a dataset.
/// @param dataset dataset to read.
/// @param calib calibration; cameras it has no image size for are not checked.
/// @return false, after printing an error, when a size differs.
// WHY: the size was never compared, so intrinsics made at 1280 x 800 were used
// on 640 x 400 images with a focal length twice too large.
[[nodiscard]] bool imageSizesMatch(VioDataset& dataset,
                                   const Calibration<double>& calib);

/// File beside calibration.json that says how the camera step ended.
inline constexpr const char* CAMERA_STATUS_FILE = "run_status.json";
/// File beside calibration.json with the errors of each image, camera step.
inline constexpr const char* REPORT_FILE = "per_image_reprojection.csv";
/// File beside calibration.json that says how the camera-IMU step ended.
inline constexpr const char* IMU_STATUS_FILE = "run_status_imu.json";

/// @brief Write calibration.json, and calibration.yaml when given, into a
/// folder.
/// @param folder folder path ending in a separator.
/// @param calib calibration to save.
/// @param yaml text of calibration.yaml (see calibToYaml); empty writes none.
/// @return false after printing an error.
[[nodiscard]] bool saveCalibFiles(const std::string& folder,
                                  const Calibration<double>& calib,
                                  const std::string& yaml = "");

/// @brief Text with the characters a JSON string cannot hold escaped.
[[nodiscard]] std::string jsonEscaped(const std::string& text);

/// @brief Whether a finished step could be saved, before it is solved.
/// @param result_folder the --result-path, ending in a separator.
/// @return false, after printing an error, when a run folder cannot be made in
/// it, or the folder or a result file that is already there cannot be written.
[[nodiscard]] bool resultFolderIsWritable(const std::string& result_folder);

/// @brief Most threads corner detection uses: half the cores, at least one,
/// or BASALT_CALIB_DETECT_THREADS when that is a number from 1 to the cores.
[[nodiscard]] unsigned detectionThreads();

/// @brief Threads corner detection may use within a RAM budget.
/// @param largest_frame_pixels pixels of the largest image.
/// @param budget bytes the detector may take.
/// @param max_threads from detectionThreads(), at least 1.
/// @return the most threads, up to max_threads, whose detector buffers fit
/// the budget; 1 when not even one fits.
[[nodiscard]] unsigned detectionThreadsThatFit(uint64_t largest_frame_pixels,
                                               uint64_t budget,
                                               unsigned max_threads);

/// @brief Peak RAM a calibration run is expected to need.
/// @param images the reader's image memory, from
/// DatasetIoFactory::estimateImageMemory.
/// @param detect_threads threads detecting corners at the same time; 0 for
/// a run that detects nothing.
/// @return bytes: stored images, plus detector buffers for the largest image
/// on each thread, plus a fixed part for corners, poses and the solver.
[[nodiscard]] uint64_t runMemoryBytes(const ImageMemoryEstimate& images,
                                      unsigned detect_threads);

/// @brief Peak RAM of a run as it will be made: without detection when the
/// corners are saved, and with detection on as many threads as fit.
/// @param images as for runMemoryBytes.
/// @param available bytes free, 0 when unknown.
/// @param corners_cached true when the run reuses saved corners.
/// @param[out] threads detection threads the figure counts, 0 for none.
/// @return bytes; above available only when one detection thread does not
/// fit, or the stored images alone do not.
[[nodiscard]] uint64_t fittedRunMemoryBytes(const ImageMemoryEstimate& images,
                                            uint64_t available,
                                            bool corners_cached,
                                            unsigned& threads);

/// @brief Runs estimated above this many bytes take the one-large-run lock.
/// @return 2000000000, or BASALT_CALIB_LARGE_RUN_BYTES when it is set to a
/// number that starts with a digit.
[[nodiscard]] uint64_t largeRunBytes();

/// @brief MemAvailable from /proc/meminfo.
/// @return bytes, or 0 when it cannot be read.
[[nodiscard]] uint64_t availableRamBytes();

/// @brief The one-large-run lock file: BASALT_CALIB_LOCK_DIR/basalt_calib.lock
/// when that is set (tests), else in /run/user/<uid> when that folder is the
/// user's own with mode 0700, else /tmp/basalt_calib-<uid>.lock.
[[nodiscard]] std::string largeRunLockPath();

/// @brief What reserveMemoryForRun decides from the numbers alone.
struct RamDecision {
  bool refuse = false;  ///< larger than the free RAM, and refuse_low_ram
  bool warn = false;    ///< larger than the free RAM, run anyway
  bool lock = false;    ///< large, or size unknown: take the lock first
};

/// @brief Decide from the estimate and the free RAM.
/// @param needed bytes from runMemoryBytes, 0 when unknown.
/// @param available bytes free, 0 when unknown.
/// @param large_bytes from largeRunBytes.
/// @param refuse_low_ram as for reserveMemoryForRun.
/// @return refuse, warn and lock; refuse and warn are never both set.
[[nodiscard]] RamDecision decideRam(uint64_t needed, uint64_t available,
                                    uint64_t large_bytes, bool refuse_low_ram);

/// @brief Check RAM and take the one-large-run lock before a recording is
/// read. A large run, or one whose size cannot be estimated, holds the lock
/// until releaseLargeRunLock or the end of the program; the kernel drops it
/// when the program is killed.
/// @param dataset_type the --dataset-type.
/// @param path the --dataset-path.
/// @param cam_topics the --cam-topics.
/// @param refuse_low_ram true when a person started the load and can close
/// other programs: a run that needs more than the free RAM is refused. False
/// only warns; the run continues.
/// @param corners_cached true when the run reuses saved corners: detection
/// is then left out of the estimate.
/// @return false, after printing an error, when another large run holds the
/// lock, the lock file cannot be used, or refuse_low_ram and the free RAM is
/// too small. The lock is not held after false.
[[nodiscard]] bool reserveMemoryForRun(const std::string& dataset_type,
                                       const std::string& path,
                                       const std::vector<std::string>& cam_topics,
                                       bool refuse_low_ram,
                                       bool corners_cached = false);

/// @brief Ask the running calibration step to stop between frames or solver
/// iterations. It then saves nothing. Cleared by clearCancel.
void requestCancel();

/// @brief Forget an earlier requestCancel, before a new step starts.
void clearCancel();

/// @brief True after requestCancel until clearCancel.
[[nodiscard]] bool cancelRequested();

/// @brief Drop the one-large-run lock if this program holds it, for a load
/// that was refused after reserveMemoryForRun and keeps no recording.
void releaseLargeRunLock();

/// @brief Releases the one-large-run lock at the end of a load unless the
/// load kept its recording.
/// @note The lock belongs to the whole process, so this is right only while
/// the process holds one recording at a time; both programs and the app
/// release the old recording before loading another.
class LargeRunLockGuard {
 public:
  LargeRunLockGuard() = default;
  LargeRunLockGuard(const LargeRunLockGuard&) = delete;
  LargeRunLockGuard& operator=(const LargeRunLockGuard&) = delete;
  ~LargeRunLockGuard() {
    if (!kept_) releaseLargeRunLock();
  }
  /// @brief The load kept its recording, so the lock stays held.
  void keep() { kept_ = true; }

 private:
  bool kept_ = false;
};

/// @brief The folder that keeps one finished calibration step,
/// runs/yyyymmddhhmmss_step/ in the result folder.
///
/// Use: create(), write the files of the step into path(), then finish(), or
/// keep() to leave the result folder as it is. The folder has ".tmp" added to
/// its name until every file is written and every copy can be made, so one
/// without it is complete. It is removed with the object when it was not kept.
/// Not for two programs that save into one result folder at the same time.
class RunFolder {
 public:
  /// @brief Name a step; makes nothing until create().
  /// @param result_folder the --result-path, ending in a separator.
  /// @param step "camera" or "imu".
  RunFolder(const std::string& result_folder, const std::string& step);
  ~RunFolder();
  RunFolder(const RunFolder&) = delete;
  RunFolder& operator=(const RunFolder&) = delete;

  /// @brief Make the unfinished folder.
  /// @param now time for the name. When a run of that second or a later one
  /// exists, the name is the number after the newest one, so names always
  /// sort in the order the runs finished.
  /// @return false after printing an error.
  [[nodiscard]] bool create(std::time_t now);

  /// @brief Folder to write the files into, ending in a separator. keep() and
  /// finish() change it to the final name.
  const std::string& path() const { return path_; }

  /// @brief Keep the folder, without a copy in the result folder.
  /// @return false after printing an error.
  [[nodiscard]] bool keep();

  /// @brief Keep the folder and copy its files into the result folder.
  ///
  /// Every copy is written in full before any older file is replaced. A
  /// calibration.yaml of an older save is renamed to calibration.yaml.old, or
  /// .old2 and so on, when this step has none; a read-only one refuses the
  /// save.
  /// @param replaced names to remove from the result folder, because they
  /// describe the older calibration.json. They go even when this step has no
  /// file of that name.
  /// @return false after printing an error. Unless isKept(), the result folder
  /// is then as it was.
  [[nodiscard]] bool finish(const std::vector<std::string>& replaced);

  /// @brief Whether the folder is complete and stays, also when a copy then
  /// failed.
  bool isKept() const { return kept_; }

 private:
  /// @brief Names of the files in path(), sorted. Empty after printing an
  /// error when there is no calibration.json or the folder cannot be read.
  std::vector<std::string> fileNames() const;

  /// @brief Write every copy in full beside its target.
  /// @return false after printing an error.
  bool prepareCopies(const std::vector<std::string>& names,
                     std::deque<PendingFile>& copies) const;

  /// @brief Remove the files of finish()'s parameter.
  /// @param names files of this step.
  /// @return false after printing an error.
  bool removeReplaced(const std::vector<std::string>& replaced,
                      const std::vector<std::string>& names) const;

  std::string result_folder_;
  std::string step_;
  std::string final_path_;  //!< path_ without ".tmp"
  std::string path_;        //!< empty until create()
  bool kept_ = false;
};

/// @brief Find the camera calibration a step should start from.
///
/// The calibration.json in the result folder decides. The result of a kept
/// camera run gives that run, and the result of a camera-IMU run gives the
/// camera run it started from. One that was edited, copied in, or saved by an
/// older version is used itself.
/// @param result_folder the --result-path, ending in a separator.
/// @param[out] folder folder of the camera calibration, ending in a separator;
/// the result folder when there is none.
/// @return false, after printing an error, when runs/ cannot be read, or the
/// file is a camera-IMU result whose camera run is gone.
[[nodiscard]] bool cameraResultFolder(const std::string& result_folder,
                                      std::string& folder);

/// @brief Whether a calibration can be solved from or saved: at least one
/// camera, one T_i_c per camera, finite intrinsics with fx and fy above 0, and
/// finite extrinsics with unit quaternions.
[[nodiscard]] bool calibIsUsable(const Calibration<double>& calib);

/// @brief Whether a calibration is the result of a camera-IMU step.
/// @param calib calibration that calibIsUsable.
/// @return true when the first camera is not at the origin of the IMU frame,
/// where the camera step puts it.
[[nodiscard]] bool isCameraImuResult(const Calibration<double>& calib);

/// @brief Drop cached corner sets that cannot belong to a dataset.
/// @param[in,out] corners map loaded from a corner cache.
/// @param timestamps image timestamps of the dataset.
/// @param num_cams cameras in the dataset.
/// @param grid_size corners on the AprilGrid; 0 skips the id range check.
/// @return number of entries dropped.
size_t dropForeignCorners(CalibCornerMap& corners,
                          const std::vector<int64_t>& timestamps,
                          size_t num_cams, size_t grid_size);

/// @brief Drop cached initial poses that cannot belong to a dataset or are
/// not a pose: not finite, or a quaternion that is not a unit one.
/// @param[in,out] poses map loaded from a pose cache.
/// @param timestamps image timestamps of the dataset.
/// @param num_cams cameras in the dataset.
/// @return number of entries dropped.
size_t dropForeignPoses(CalibInitPoseMap& poses,
                        const std::vector<int64_t>& timestamps,
                        size_t num_cams);

/// @brief Rotation that best maps one set of angular rates onto another.
/// @param from rates in the first frame, rad/s.
/// @param to the same rates in the second frame, same length.
/// @param[out] R_to_from set only on success.
/// @return false, after printing why, with fewer than three pairs, a value
/// that is not finite, or rates in either frame that do not cover all three
/// axes.
[[nodiscard]] bool rotationFromRates(
    const Eigen::aligned_vector<Eigen::Vector3d>& from,
    const Eigen::aligned_vector<Eigen::Vector3d>& to,
    Eigen::Matrix3d& R_to_from);

/// @brief IMU rate from the first 101 gyro samples, or fewer if there are
/// fewer.
///
/// The mean gap is used, unless it is more than a factor of 1.5 from the
/// median of that mean over every stretch of 101 samples in the recording.
/// Then a stamp is taken to be wrong and the median is used.
/// @param gyro gyro samples in recording order.
/// @return the rate in Hz, or 0 with fewer than two samples or when the
/// stamps do not increase overall.
[[nodiscard]] double imuRateHz(const Eigen::aligned_vector<GyroData>& gyro);

/// @brief Rule for rejecting corners after a solve.
struct CornerRejectRule {
  double threshold_px = 0.0;  //!< reject a corner whose error is above this
  double max_rejected_fraction = 0.5;  //!< drop a frame that loses more
  size_t min_kept = 15;  //!< drop a frame left with fewer corners than this
};

/// @brief Corners and frames to leave out of the next solve.
struct CornerRejection {
  /// Per frame, indices into CalibCornerData::corners, ascending. A frame
  /// with no rejected corner has no entry.
  std::map<TimeCamId, std::vector<size_t>> corners;
  std::set<TimeCamId> frames;  //!< frames dropped whole

  /// @brief Whether both leave the same corners out of the solve. The corner
  /// list of a dropped frame is not compared, none of its corners is used.
  // WHY: the list of a dropped frame changes with every refit although the
  // solve does not, which cost refits and could end a run as not settled.
  bool operator==(const CornerRejection& o) const {
    if (frames != o.frames) return false;
    const auto used = [](const CornerRejection& r) {
      std::map<TimeCamId, std::vector<size_t>> out = r.corners;
      for (const TimeCamId& frame : r.frames) out.erase(frame);
      return out;
    };
    return used(*this) == used(o);
  }
  /// @brief Opposite of operator==.
  bool operator!=(const CornerRejection& o) const { return !(*this == o); }
};

/// @brief How one camera's frame took part in a solve, for the image view.
struct FrameOverlayState {
  bool has_pose = false;  //!< the solver holds a pose, so solved marks exist
  bool held_out = false;  //!< kept out of the solve by --holdout-every
  bool dropped = false;   //!< dropped whole by --reject-px
  /// Indices into CalibCornerData::corners left out by --reject-px, ascending.
  std::vector<size_t> rejected;
};

/// @brief Work out FrameOverlayState for one frame and camera.
/// @param tcid frame time and camera.
/// @param num_corners corners detected in it.
/// @param min_corners fewest corners a frame needs to get a pose.
/// @param solver_has_pose the solver holds a pose for the frame time.
/// @param holdout_frames times held out of the solve.
/// @param rejection what --reject-px left out.
/// @return the state; has_pose is false for a dropped frame.
// WHY: the solver answers a frame it has no pose for with an identity pose,
// so marks projected for such a frame are wrong and must not be drawn.
inline FrameOverlayState frameOverlayState(
    const TimeCamId& tcid, size_t num_corners, size_t min_corners,
    bool solver_has_pose, const std::set<int64_t>& holdout_frames,
    const CornerRejection& rejection) {
  FrameOverlayState st;
  st.dropped = rejection.frames.count(tcid) > 0;
  st.has_pose = num_corners >= min_corners && solver_has_pose && !st.dropped;
  st.held_out = holdout_frames.count(tcid.frame_id) > 0;
  const auto it = rejection.corners.find(tcid);
  if (it != rejection.corners.end()) st.rejected = it->second;
  return st;
}

/// @brief A point in full-size image pixels.
using OverlayPoint = std::array<float, 2>;

/// @brief Marks of one camera in one frame, as plain data for an image view.
struct FrameOverlay {
  FrameOverlayState state;
  std::vector<OverlayPoint> corners;   //!< detected corners
  std::vector<int> corner_ids;         //!< grid corner number of each
  std::vector<OverlayPoint> detector_rejected;  //!< refused by the detector
  std::vector<OverlayPoint> first_guess;  //!< grid corners at the first pose
  std::vector<OverlayPoint> solved;    //!< grid corners at the solved pose
  std::vector<int> solved_ids;         //!< grid corner number of each solved
};

/// @brief Copy the marks of one frame and camera into plain data.
/// @param detected corners the detector kept.
/// @param detector_rejected corners the detector refused.
/// @param first_guess the frame's initial pose data, or nullptr.
/// @param projected every grid corner projected with the solved pose, or
/// nullptr; read only when state.has_pose.
/// @param state how the frame took part in the solve.
/// @return the marks; solved is empty for a frame without a pose.
inline FrameOverlay makeFrameOverlay(const CalibCornerData& detected,
                                     const CalibCornerData& detector_rejected,
                                     const CalibInitPoseData* first_guess,
                                     const ProjectedCornerData* projected,
                                     FrameOverlayState state) {
  BASALT_ASSERT(detected.corners.size() == detected.corner_ids.size());
  const auto point = [](const Eigen::Vector2d& p) {
    return OverlayPoint{static_cast<float>(p[0]), static_cast<float>(p[1])};
  };
  FrameOverlay out;
  out.state = std::move(state);
  out.corner_ids = detected.corner_ids;
  for (const auto& c : detected.corners) out.corners.push_back(point(c));
  for (const auto& c : detector_rejected.corners) {
    out.detector_rejected.push_back(point(c));
  }
  if (first_guess != nullptr) {
    for (const auto& c : first_guess->reprojected_corners) {
      out.first_guess.push_back(point(c));
    }
  }
  if (projected != nullptr && out.state.has_pose) {
    BASALT_ASSERT(projected->corners_proj.size() ==
                  projected->corners_proj_success.size());
    for (size_t i = 0; i < projected->corners_proj.size(); i++) {
      if (!projected->corners_proj_success[i]) continue;
      out.solved.push_back(point(projected->corners_proj[i]));
      out.solved_ids.push_back(static_cast<int>(i));
    }
  }
  return out;
}

/// @brief Mean distance between detected and solved marks of one frame, the
/// number the reprojection report gives for it.
/// @param frame marks of one frame and camera.
/// @return the mean in px over corners in the solve, or a negative value
/// when the frame has no pose or no corner with a solved mark.
inline double frameOverlayMeanPx(const FrameOverlay& frame) {
  if (!frame.state.has_pose) return -1.0;
  BASALT_ASSERT(frame.corners.size() == frame.corner_ids.size());
  BASALT_ASSERT(frame.solved.size() == frame.solved_ids.size());
  std::unordered_map<int, size_t> solved_at;
  for (size_t i = 0; i < frame.solved_ids.size(); i++) {
    solved_at[frame.solved_ids[i]] = i;
  }
  double sum = 0;
  size_t n = 0;
  for (size_t k = 0; k < frame.corners.size(); k++) {
    if (std::binary_search(frame.state.rejected.begin(),
                           frame.state.rejected.end(), k)) {
      continue;
    }
    const auto it = solved_at.find(frame.corner_ids[k]);
    if (it == solved_at.end()) continue;
    const OverlayPoint& s = frame.solved[it->second];
    sum += std::hypot(static_cast<double>(frame.corners[k][0]) - s[0],
                      static_cast<double>(frame.corners[k][1]) - s[1]);
    n++;
  }
  return n > 0 ? sum / static_cast<double>(n) : -1.0;
}

/// @brief Reprojection error of one camera gathered by where each corner
/// lies off the optical axis, for the plots "Error by angle" and "Error by
/// direction". Bins are BIN_DEG wide and hold the sum and count of errors.
struct AngleErrorBins {
  static constexpr int BIN_DEG = 2;  //!< bin width, degrees
  static constexpr size_t ANGLE_BINS = 180 / BIN_DEG;  //!< 0 to 180 degrees
  /// Bins of the direction axis, -180 to 180 degrees.
  static constexpr size_t DIRECTION_BINS = 360 / BIN_DEG;
  static constexpr double ANGLE_FIRST_DEG = 0.0;  //!< lower edge of bin 0
  static constexpr double DIRECTION_FIRST_DEG = -180.0;  //!< lower edge of bin 0

  std::array<double, ANGLE_BINS> angle_sum{};         //!< px
  std::array<uint32_t, ANGLE_BINS> angle_num{};       //!< corners
  std::array<double, DIRECTION_BINS> direction_sum{};    //!< px
  std::array<uint32_t, DIRECTION_BINS> direction_num{};  //!< corners

  /// @brief Bin of a value on an axis that starts at first_deg.
  /// @param deg the value, degrees, from first_deg up to and including the
  /// end of the last bin.
  /// @param first_deg lower edge of bin 0, degrees.
  /// @param num_bins bins on the axis.
  /// @return the bin, from 0 to num_bins - 1.
  // WHY: atan2 returns exactly pi for a point straight behind the camera or
  // on the negative y axis, which is one past the last bin.
  static size_t binOf(double deg, double first_deg, size_t num_bins) {
    BASALT_ASSERT(num_bins > 0);
    BASALT_ASSERT(std::isfinite(deg) && deg >= first_deg);
    const size_t bin = static_cast<size_t>((deg - first_deg) / BIN_DEG);
    return std::min(bin, num_bins - 1);
  }

  /// @brief Count one corner.
  /// @param p_cam the grid corner in the camera frame, z along the optical
  /// axis.
  /// @param error_px distance between the detected and the solved corner,
  /// at least 0.
  void add(const Eigen::Vector3d& p_cam, double error_px) {
    BASALT_ASSERT(p_cam.allFinite());
    BASALT_ASSERT(std::isfinite(error_px) && error_px >= 0);
    constexpr double RAD_TO_DEG = 180.0 / M_PI;
    // Angle between the corner and the optical axis, 0 to 180.
    const double angle_deg =
        std::atan2(std::hypot(p_cam[0], p_cam[1]), p_cam[2]) * RAD_TO_DEG;
    // Direction around the axis, -180 to 180. 0 is along the camera's y
    // axis (down in the picture) and 90 along its x axis (right), as the
    // camera models' own angle output gives it.
    const double direction_deg = std::atan2(p_cam[0], p_cam[1]) * RAD_TO_DEG;
    const size_t a = binOf(angle_deg, ANGLE_FIRST_DEG, ANGLE_BINS);
    const size_t d = binOf(direction_deg, DIRECTION_FIRST_DEG, DIRECTION_BINS);
    angle_sum[a] += error_px;
    angle_num[a]++;
    direction_sum[d] += error_px;
    direction_num[d]++;
  }

  /// @brief Middle of a bin.
  /// @param bin the bin, from 0 to DIRECTION_BINS - 1.
  /// @param first_deg lower edge of bin 0: ANGLE_FIRST_DEG or
  /// DIRECTION_FIRST_DEG.
  /// @return degrees, inside the axis that starts at first_deg.
  static double centreDeg(size_t bin, double first_deg) {
    BASALT_ASSERT(bin < DIRECTION_BINS);
    return first_deg + BIN_DEG * (static_cast<double>(bin) + 0.5);
  }
};

/// @brief Add one frame's corners to a camera's error by angle and direction.
/// @param cc detected corners of the frame.
/// @param rc the grid corners at the solved pose, by corner id.
/// @param state how the frame took part in the solve.
/// @param T_c_w solved pose of the frame, world to camera; not read for a
/// frame without a pose.
/// @param grid_points grid corners in the world frame, by corner id.
/// @param[in,out] bins the camera's bins.
// WHY: the corners counted are those of the status file's mean error: the
// frame has a pose (without one the solver answers with an identity pose and
// the error means nothing), is not held out, and the corner was not left out
// by --reject-px. A corner whose solved position is not a number is left
// out too: it comes from the solve, so it must not stop the program.
inline void addAngleErrors(
    const CalibCornerData& cc, const ProjectedCornerData& rc,
    const FrameOverlayState& state, const Eigen::Matrix4d& T_c_w,
    const Eigen::aligned_vector<Eigen::Vector4d>& grid_points,
    AngleErrorBins& bins) {
  BASALT_ASSERT(cc.corners.size() == cc.corner_ids.size());
  BASALT_ASSERT(rc.corners_proj.size() == rc.corners_proj_success.size());
  if (!state.has_pose || state.held_out) return;
  for (size_t k = 0; k < cc.corner_ids.size(); k++) {
    const size_t id = static_cast<size_t>(cc.corner_ids[k]);
    if (id >= rc.corners_proj.size() || id >= grid_points.size() ||
        !rc.corners_proj_success[id]) {
      continue;
    }
    if (std::binary_search(state.rejected.begin(), state.rejected.end(), k)) {
      continue;
    }
    const Eigen::Vector4d p_cam = T_c_w * grid_points[id];
    const double error_px = (cc.corners[k] - rc.corners_proj[id]).norm();
    if (!p_cam.allFinite() || !std::isfinite(error_px)) continue;
    bins.add(p_cam.head<3>(), error_px);
  }
}

/// @brief Readings against the fitted motion of the camera + IMU step, for the
/// plots "Accel", "Gyro", "Position" and "Rotation error". Every series of a
/// group has one value per time; a value that does not exist is NaN.
struct MotionPlots {
  /// Most samples kept of a series, so a long recording stays quick to send
  /// and to draw.
  static constexpr size_t MAX_SAMPLES = 4000;
  using Axes = std::array<std::vector<double>, 3>;  //!< x, y, z

  std::vector<double> imu_t_s;  //!< seconds after the first IMU reading
  Axes accel_raw;               //!< accelerometer readings, m/s^2
  Axes accel_fit;  //!< what the fitted motion makes it read, m/s^2
  Axes gyro_raw;   //!< gyro readings, rad/s
  Axes gyro_fit;   //!< what the fitted motion makes it read, rad/s

  /// Image stamps, without the camera time offset, on the same zero as
  /// imu_t_s; negative for an image before the first IMU reading.
  std::vector<double> pose_t_s;
  Axes position_measured;  //!< IMU position from the grid in camera 0, m
  Axes position_fit;       //!< IMU position of the fitted motion, m
  /// Angle between the measured and the fitted orientation, degrees.
  std::vector<double> rotation_error_deg;

  /// @brief Step that thins n samples to at most MAX_SAMPLES.
  /// @return 1 when n fits, else the smallest step that does.
  static size_t stride(size_t n) {
    return n <= MAX_SAMPLES ? 1 : (n + MAX_SAMPLES - 1) / MAX_SAMPLES;
  }

  /// @brief Add the readings of one IMU time.
  /// @param t_s seconds after the first IMU reading.
  /// @param accel accelerometer reading, m/s^2.
  /// @param accel_fitted what the fitted motion makes it read, m/s^2; NaN
  /// where the motion has no value.
  /// @param gyro gyro reading, rad/s.
  /// @param gyro_fitted what the fitted motion makes it read, rad/s; NaN
  /// where the motion has no value.
  void addImu(double t_s, const Eigen::Vector3d& accel,
              const Eigen::Vector3d& accel_fitted, const Eigen::Vector3d& gyro,
              const Eigen::Vector3d& gyro_fitted) {
    BASALT_ASSERT(std::isfinite(t_s));
    BASALT_ASSERT(imu_t_s.size() < MAX_SAMPLES);
    imu_t_s.push_back(t_s);
    for (size_t k = 0; k < 3; k++) {
      accel_raw[k].push_back(accel[k]);
      accel_fit[k].push_back(accel_fitted[k]);
      gyro_raw[k].push_back(gyro[k]);
      gyro_fit[k].push_back(gyro_fitted[k]);
    }
  }

  /// @brief Add the positions of one image time.
  /// @param t_s image stamp, seconds after the first IMU reading.
  /// @param measured IMU position from the grid, m; NaN for a frame without a
  /// pose.
  /// @param fitted IMU position of the fitted motion, m; NaN where the motion
  /// has no value.
  /// @param error_deg angle between the two orientations, degrees; NaN unless
  /// both exist.
  void addPose(double t_s, const Eigen::Vector3d& measured,
               const Eigen::Vector3d& fitted, double error_deg) {
    BASALT_ASSERT(std::isfinite(t_s));
    BASALT_ASSERT(pose_t_s.size() < MAX_SAMPLES);
    pose_t_s.push_back(t_s);
    for (size_t k = 0; k < 3; k++) {
      position_measured[k].push_back(measured[k]);
      position_fit[k].push_back(fitted[k]);
    }
    rotation_error_deg.push_back(error_deg);
  }
};

/// @brief The fitted vignette of every camera, for the plot "Vignette". Built
/// once by the thread that owns the calibrator and never changed afterwards.
struct VignettePlot {
  /// Per camera, brightness against the distance from the optical centre:
  /// index = distance in px, value relative to the largest spline knot of
  /// all cameras.
  std::vector<std::vector<double>> value;
  /// Per camera and distance, the image samples the fit used there. A
  /// distance with 0 samples is the curve carried on, not a measurement.
  std::vector<std::vector<uint32_t>> samples;
};

/// @brief Everything an image view draws for one calibration step. Built by
/// the thread that owns the calibrator and never changed afterwards, so any
/// thread may read it.
struct CalibOverlay {
  std::vector<int64_t> timestamps;  //!< frame times, index = frame number
  size_t num_cams = 0;
  bool solved = false;  //!< a calibration exists, so frames may have solved marks
  std::unordered_map<TimeCamId, FrameOverlay> frames;
  /// Error by angle and by direction, one entry per camera, over the corners
  /// the solve used. Empty when the step has no solve or no such plots.
  std::vector<AngleErrorBins> angle_errors;
  /// Readings and fitted motion of the camera + IMU step. Empty for the
  /// camera step and for a recording without IMU readings.
  MotionPlots motion;

  /// @brief Marks of one frame and camera.
  /// @return an empty set when the frame has none.
  const FrameOverlay& at(size_t frame, size_t cam) const {
    static const FrameOverlay none;
    if (frame >= timestamps.size()) return none;
    const auto it = frames.find(TimeCamId(timestamps[frame], cam));
    return it == frames.end() ? none : it->second;
  }
};

/// @brief Solver options of the camera step. Single steps use the fields as
/// they are set; the defaults are what --no-gui and run_all use.
struct CamSolverOptions {
  static constexpr double DEFAULT_HUBER_THRESH = 4.0;  //!< px
  /// Largest undamped increment that counts as converged.
  static constexpr double DEFAULT_STOP_THRESH = 1e-8;

  double huber_thresh = DEFAULT_HUBER_THRESH;  //!< Huber threshold, px, > 0
  bool opt_intr = true;  //!< solve the intrinsics, not only the poses
  bool opt_until_convg = false;  //!< unused; nothing reads it
  double stop_thresh = DEFAULT_STOP_THRESH;  //!< see DEFAULT_STOP_THRESH

  /// @brief Set the options run_all must use back to their defaults, and
  /// clear opt_until_convg.
  /// @return true when huber_thresh, stop_thresh or opt_intr was changed.
  // WHY: run_all is the --no-gui run started from the app, and its files are
  // compared with headless ones. An option left at another value would change
  // the result without any record of it in run_status.json.
  bool resetForRunAll() {
    const bool changed = huber_thresh != DEFAULT_HUBER_THRESH ||
                         stop_thresh != DEFAULT_STOP_THRESH || !opt_intr;
    huber_thresh = DEFAULT_HUBER_THRESH;
    stop_thresh = DEFAULT_STOP_THRESH;
    opt_intr = true;
    opt_until_convg = false;
    return changed;
  }
};

/// Length of the pinhole-radtan8 parameter vector
/// [fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6].
inline constexpr int RADTAN8_PARAM_COUNT = 12;
/// @brief Indices of k3 to k6 in that vector.
/// @return the terms a four-term model fixes at 0.
inline const std::vector<int> &radtan8HighTerms() {
  static const std::vector<int> terms = {8, 9, 10, 11};
  return terms;
}

/// @brief Whether every camera is pinhole-radtan8 with k3 to k6 at exactly 0,
/// as --radtan8-terms 4 leaves them.
/// @param calib calibration to check.
/// @return false for no cameras or any other model.
template <class Scalar>
bool hasFourTermIntrinsics(const Calibration<Scalar>& calib) {
  if (calib.intrinsics.empty()) return false;
  for (const auto& cam : calib.intrinsics) {
    if (cam.getName() != "pinhole-radtan8") return false;
    const auto p = cam.getParam();
    BASALT_ASSERT(p.size() == RADTAN8_PARAM_COUNT);
    for (const int k : radtan8HighTerms()) {
      if (p[k] != Scalar(0)) return false;
    }
  }
  return true;
}

/// @brief What the camera-IMU step does with opt_intr before a solve.
enum class IntrinsicsRule {
  OFF,          //!< opt_intr is off, as by default
  LOCKED_OFF,   //!< opt_intr was on for a four-term result and is now off
  ON_WARNING,   //!< opt_intr is on for another result; warn
};

/// @brief Solver options of the camera-IMU step. Single steps use the fields
/// as they are set. The scripted optimize sets
/// opt_cam_time_offset itself for its two passes.
struct CamImuSolverOptions {
  bool opt_intr = false;  //!< solve the camera intrinsics as well
  bool opt_poses = false;  //!< add the initial camera poses as measurements
  bool opt_corners = true;  //!< add the grid corners as measurements
  bool opt_cam_time_offset = false;  //!< solve the camera-IMU time offset
  bool opt_imu_scale = false;  //!< solve the IMU scale and misalignment
  bool opt_mocap = false;  //!< add the motion capture poses as measurements
  double huber_thresh = 4.0;  //!< Huber threshold, px, > 0
  bool opt_until_convg = false;  //!< unused; nothing reads it
  double stop_thresh = 1e-8;  //!< converged below this undamped increment

  /// @brief Apply the opt_intr rule before a solve.
  /// @param four_term whether the camera result has four terms, see
  /// hasFourTermIntrinsics.
  /// @return what was decided, for the message.
  // WHY: the camera-IMU solve ignores the four-term lock of the camera step
  // (linearize.h fixed_intrinsics), so opt_intr switched on freed k3 to k6 and
  // turned a four-term result into an eight-term one fitted to IMU motion.
  IntrinsicsRule applyIntrinsicsRule(bool four_term) {
    if (!opt_intr) return IntrinsicsRule::OFF;
    if (four_term) {
      opt_intr = false;
      return IntrinsicsRule::LOCKED_OFF;
    }
    return IntrinsicsRule::ON_WARNING;
  }
};

/// @brief The worse of two exit codes of basalt_calibrate, where 0 is
/// done, 1 is failed and 2 is saved but not converged.
/// @param a first exit code, 0, 1 or 2.
/// @param b second exit code, 0, 1 or 2.
/// @return 1 when either is 1, else the larger.
// WHY: a plain maximum ranks 2 above 1, so a script that got "not converged"
// from one step and a failure from another reported only the first.
inline int worseExitCode(int a, int b) {
  if (a == 1 || b == 1) return 1;
  return a > b ? a : b;
}

/// @brief Scale a rejection threshold given for an 800 px high image.
/// @param px_at_800 threshold in pixels at 800 px image height, above 0.
/// @param image_height height of the calibrated image in pixels, above 0.
/// @return threshold in pixels of the calibrated image.
inline double scaledRejectThreshold(double px_at_800, int image_height) {
  BASALT_ASSERT(px_at_800 > 0 && image_height > 0);
  return px_at_800 * static_cast<double>(image_height) / 800.0;
}

/// @brief Decide which corners and frames the next solve leaves out.
///
/// The decision uses only the errors passed in, never an earlier decision,
/// so a corner or frame comes back when the errors passed in are under the
/// threshold again. How the caller scores a dropped frame decides whether
/// that can happen. An error that is not finite counts as rejected.
/// @param errors_px per frame, the reprojection error of every detected
/// corner against the current model, in CalibCornerData::corners order.
/// @param rule threshold and frame rule; threshold_px above 0.
/// @return the rejected set, in TimeCamId order.
inline CornerRejection selectRejectedCorners(
    const std::map<TimeCamId, std::vector<double>>& errors_px,
    const CornerRejectRule& rule) {
  BASALT_ASSERT(rule.threshold_px > 0);
  BASALT_ASSERT(rule.max_rejected_fraction >= 0 &&
                rule.max_rejected_fraction <= 1);

  CornerRejection out;
  for (const auto& kv : errors_px) {
    const std::vector<double>& errors = kv.second;
    std::vector<size_t> rejected;
    for (size_t k = 0; k < errors.size(); k++) {
      // NOTE: written so that NaN, which fails every comparison, is rejected.
      if (!(errors[k] <= rule.threshold_px)) rejected.emplace_back(k);
    }
    if (rejected.empty()) continue;

    const size_t kept = errors.size() - rejected.size();
    const bool most_lost =
        static_cast<double>(rejected.size()) >
        rule.max_rejected_fraction * static_cast<double>(errors.size());
    if (most_lost || kept < rule.min_kept) out.frames.insert(kv.first);
    out.corners.emplace(kv.first, std::move(rejected));
  }
  return out;
}

/// Share of a camera's usable frames below which the camera step warns.
constexpr double MIN_USED_FRAME_SHARE = 0.8;

/// @brief Whether a camera solved on too few of the frames it could have.
/// @param used frames in the solve.
/// @param usable frames with enough corners that were not held out.
/// @return true when used is under MIN_USED_FRAME_SHARE of usable.
[[nodiscard]] inline bool usedFrameShareIsLow(size_t used, size_t usable) {
  return static_cast<double>(used) <
         MIN_USED_FRAME_SHARE * static_cast<double>(usable);
}

/// @brief Stop rule for a camera-IMU solve with the time offset free: the
/// time offset and the camera positions have stopped moving, and the cost has
/// almost stopped falling.
class SettledAnswer {
 public:
  /// Last accepted steps that must stay within the limits. Rejected steps
  /// between them are passed over.
  static constexpr size_t STEPS = 10;
  /// Time offset move that is too large, 0.001 ms.
  static constexpr int64_t OFFSET_LIMIT_NS = 1000;
  /// Camera position move that is too large, 0.01 mm.
  static constexpr double POSITION_LIMIT_M = 1e-5;
  /// Cost drop over the STEPS steps that is too large, as a fraction of it.
  static constexpr double COST_DROP_LIMIT = 1e-5;

  /// @brief Record the state after one solver step.
  /// @param step_accepted false when the solver rejected the step.
  /// @param cost cost after the step.
  /// @param offset_ns camera time offset.
  /// @param T_i_c camera poses in the IMU frame, as many on every call.
  /// @return true when the last STEPS accepted steps stayed within the limits.
  [[nodiscard]] bool add(bool step_accepted, double cost, int64_t offset_ns,
                         const Eigen::aligned_vector<Sophus::SE3d>& T_i_c) {
    // WHY: the answer of a stalled solve does not move either. Most of its
    // steps are rejected, and while it accepts some its cost still falls, so
    // without both tests a stall would be reported as converged.
    if (!step_accepted) return false;

    State now;
    now.cost = cost;
    now.offset_ns = offset_ns;
    for (const auto& T : T_i_c) now.positions.push_back(T.translation());
    states_.push_back(now);
    if (states_.size() > STEPS + 1) states_.pop_front();
    if (states_.size() <= STEPS) return false;
    if (!(states_.front().cost - cost < COST_DROP_LIMIT * cost)) return false;

    return std::all_of(
        states_.begin(), states_.end(), [&now](const State& past) {
          BASALT_ASSERT(past.positions.size() == now.positions.size());
          bool near = std::abs(past.offset_ns - now.offset_ns) < OFFSET_LIMIT_NS;
          for (size_t i = 0; near && i < now.positions.size(); i++) {
            near = (past.positions[i] - now.positions[i]).norm() <
                   POSITION_LIMIT_M;
          }
          return near;
        });
  }

 private:
  struct State {
    double cost = 0;
    int64_t offset_ns = 0;
    std::vector<Eigen::Vector3d> positions;
  };
  std::deque<State> states_;  //!< at most STEPS + 1, oldest first
};

/// @brief Outcome of runRejectPasses.
struct RejectPassResult {
  int refits = 0;       //!< refits done
  bool stable = false;  //!< the rejected set stopped changing
  bool ok = true;       //!< false when a refit failed
};

/// @brief Score, reject and refit until the rejected set stops changing.
/// @param max_passes most refits allowed, above 0.
/// @param[in,out] current the rejected set the model was last fitted with.
/// @param score callable returning the CornerRejection for the current model.
/// @param refit callable taking the pass index; refits the model with
/// current and returns false on failure, which ends the passes.
/// @return refits done, whether the set settled, and whether a refit failed.
template <class ScoreFn, class RefitFn>
RejectPassResult runRejectPasses(int max_passes, CornerRejection& current,
                                 ScoreFn&& score, RefitFn&& refit) {
  BASALT_ASSERT(max_passes > 0);
  RejectPassResult res;
  for (int pass = 0; pass < max_passes && !res.stable; pass++) {
    CornerRejection next = score();
    if (next == current) {
      res.stable = true;
      continue;
    }
    current = std::move(next);
    if (!refit(pass)) {
      res.ok = false;
      return res;
    }
    res.refits++;
  }
  // WHY: the loop scores before each refit, so the model from the last
  // allowed refit was never scored and a run that settled on it was reported
  // as not stable. Score it once more.
  if (!res.stable) res.stable = score() == current;
  return res;
}

}  // namespace basalt

namespace basalt {

/// @brief Read a list from a cache, refusing a length no grid can have.
/// @param ar archive to read from.
/// @param[out] list the elements read.
// WHY: cereal makes room for the stored length before it reads an element, so
// a damaged length asked for tens of GB of memory.
template <class Archive, class ListT>
void loadCornerList(Archive& ar, ListT& list) {
  constexpr cereal::size_type MAX_GRID_CORNERS = 100 * 100 * 4;
  cereal::size_type size = 0;
  ar(cereal::make_size_tag(size));
  if (size > MAX_GRID_CORNERS) {
    throw cereal::Exception("it holds a list longer than any AprilGrid");
  }
  list.resize(static_cast<size_t>(size));
  for (auto& element : list) ar(element);
}

}  // namespace basalt

namespace cereal {
template <class Archive>
void save(Archive& ar, const basalt::CalibCornerData& c) {
  ar(c.corners, c.corner_ids, c.radii);
}

template <class Archive>
void load(Archive& ar, basalt::CalibCornerData& c) {
  basalt::loadCornerList(ar, c.corners);
  basalt::loadCornerList(ar, c.corner_ids);
  basalt::loadCornerList(ar, c.radii);
}

template <class Archive>
void save(Archive& ar, const basalt::CalibInitPoseData& c) {
  ar(c.T_a_c, c.num_inliers, c.reprojected_corners);
}

template <class Archive>
void load(Archive& ar, basalt::CalibInitPoseData& c) {
  ar(c.T_a_c, c.num_inliers);
  basalt::loadCornerList(ar, c.reprojected_corners);
}
}  // namespace cereal
