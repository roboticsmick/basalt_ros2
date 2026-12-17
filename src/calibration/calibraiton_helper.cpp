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

#include <basalt/calibration/calibration_helper.h>

#include <sstream>

#include <basalt/serialization/headers_serialization.h>
#include <basalt/utils/apriltag.h>
#include <basalt/utils/filesystem.h>

#include <tbb/parallel_for.h>
#include <tbb/global_control.h>
#include <atomic>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <thread>
#include <unordered_set>

#include <opengv/absolute_pose/CentralAbsoluteAdapter.hpp>
#include <opengv/absolute_pose/methods.hpp>

#include <opengv/relative_pose/CentralRelativeAdapter.hpp>
#include <opengv/relative_pose/methods.hpp>

#include <opengv/sac/Ransac.hpp>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#include <opengv/sac_problems/absolute_pose/AbsolutePoseSacProblem.hpp>
#include <opengv/sac_problems/relative_pose/CentralRelativePoseSacProblem.hpp>
#pragma GCC diagnostic pop

#include <opencv2/calib3d/calib3d.hpp>

namespace basalt {

/// Upper bound on pose-init RANSAC trials per frame. OpenGV stops earlier once
/// its 99% confidence test is met, so clean frames do not pay for the bound.
// WHY: at 50 trials a frame with many bad corners could end without a
// consensus pose and was dropped from the solve; which frames were dropped
// then depended on the sample order.
static constexpr int RANSAC_MAX_ITERATIONS = 200;

/// @brief Build the unit bearing vectors and matching 3D target points.
/// @param[out] bearingVectors unit bearing vector per usable corner.
/// @param[out] points target point per usable corner, same order.
/// @return false when the input is inconsistent or has fewer than 8 usable
/// corners.
template <class CamT>
static bool buildBearingPairs(
    const CamT &cam_calib,
    const Eigen::aligned_vector<Eigen::Vector2d> &corners,
    const std::vector<int> &corner_ids,
    const Eigen::aligned_vector<Eigen::Vector4d> &aprilgrid_corner_pos_3d,
    opengv::bearingVectors_t &bearingVectors, opengv::points_t &points) {
  // Validate inputs
  if (corners.size() != corner_ids.size()) {
    std::cerr << "ERROR: corners.size() (" << corners.size()
              << ") != corner_ids.size() (" << corner_ids.size() << ")" << std::endl;
    return false;
  }

  if (corners.empty()) {
    return false;
  }

  for (size_t i = 0; i < corners.size(); i++) {
    // Validate corner_id bounds
    if (corner_ids[i] < 0 || static_cast<size_t>(corner_ids[i]) >= aprilgrid_corner_pos_3d.size()) {
      std::cerr << "ERROR: corner_id " << corner_ids[i] << " out of bounds (max: "
                << aprilgrid_corner_pos_3d.size() << ")" << std::endl;
      continue;
    }

    Eigen::Vector4d tmp;
    if (!cam_calib.unproject(corners[i], tmp)) {
      continue;
    }
    Eigen::Vector3d bearing = tmp.head<3>();
    Eigen::Vector3d point = aprilgrid_corner_pos_3d[corner_ids[i]].head<3>();
    bearing.normalize();

    bearingVectors.push_back(bearing);
    points.push_back(point);
  }

  return bearingVectors.size() >= 8;
}

/// @brief Refit the pose on all RANSAC inliers and keep it if it is no worse.
/// @param problem the RANSAC problem the inliers came from.
/// @param threshold inlier distance threshold of the RANSAC run.
/// @param[in,out] model pose; replaced when the refit is kept.
/// @param[in,out] inliers inlier indices; replaced when the refit is kept.
/// @return true when the refit was kept.
static bool refinePoseOnInliers(
    opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem &problem,
    double threshold, opengv::transformation_t &model,
    std::vector<int> &inliers) {
  // WHY: the RANSAC pose comes from a minimal 4-point sample, so its accuracy
  // depended on which sample happened to win. Refitting on every inlier makes
  // the start pose depend on the data, not on the draw. The refit is kept only
  // if it is finite and loses no inlier.
  opengv::transformation_t refined;
  problem.optimizeModelCoefficients(inliers, model, refined);
  if (refined.allFinite()) {
    std::vector<int> refined_inliers;
    problem.selectWithinDistance(refined, threshold, refined_inliers);
    if (refined_inliers.size() >= inliers.size()) {
      model = refined;
      inliers = refined_inliers;
      return true;
    }
  }
  return false;
}

template <class CamT>
bool estimateTransformation(
    const CamT &cam_calib,
    const Eigen::aligned_vector<Eigen::Vector2d> &corners,
    const std::vector<int> &corner_ids,
    const Eigen::aligned_vector<Eigen::Vector4d> &aprilgrid_corner_pos_3d,
    Sophus::SE3d &T_target_camera, size_t &num_inliers,
    bool *refit_kept = nullptr) {
  if (refit_kept != nullptr) *refit_kept = false;

  opengv::bearingVectors_t bearingVectors;
  opengv::points_t points;
  if (!buildBearingPairs(cam_calib, corners, corner_ids,
                         aprilgrid_corner_pos_3d, bearingVectors, points)) {
    return false;
  }

  opengv::absolute_pose::CentralAbsoluteAdapter adapter(bearingVectors, points);

  opengv::sac::Ransac<
      opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem>
      ransac;
  std::shared_ptr<opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem>
      absposeproblem_ptr(
          new opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem(
              adapter,
              opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem::
                  KNEIP,
              // WHY: OpenGV seeds its sampler from the clock by default, so
              // each run drew different point sets, started the optimiser
              // from different poses and saved a different calibration.
              // false selects OpenGV's fixed seed.
              false));
  ransac.sac_model_ = absposeproblem_ptr;

  // Validate focal length parameter
  if (cam_calib.getParam()[0] <= 0) {
    std::cerr << "ERROR: Invalid focal length: " << cam_calib.getParam()[0] << std::endl;
    return false;
  }

  ransac.threshold_ = 1.0 - cos(atan(sqrt(2.0) * 1 / cam_calib.getParam()[0]));
  ransac.max_iterations_ = RANSAC_MAX_ITERATIONS;

  // WHY: OpenGV keeps the first model it can compute even if it is not
  // finite, and on failure leaves the coefficients unset. Building an SE3 from
  // such a matrix aborts inside Sophus, which the caller's try block cannot
  // catch. Reject it here instead. A finite model with too few inliers still
  // falls through and returns its pose with false.
  if (!ransac.computeModel() || !ransac.model_coefficients_.allFinite()) {
    num_inliers = 0;
    return false;
  }

  opengv::transformation_t model = ransac.model_coefficients_;
  std::vector<int> inliers = ransac.inliers_;

  if (refinePoseOnInliers(*absposeproblem_ptr, ransac.threshold_, model,
                          inliers) &&
      refit_kept != nullptr) {
    *refit_kept = true;
  }


  T_target_camera = Sophus::SE3d(model.topLeftCorner<3, 3>(),
                                 model.topRightCorner<3, 1>());

  num_inliers = inliers.size();

  // The pose is written in both cases; false marks it as too weak to use.
  return inliers.size() > 8;
}

/// @brief Print one warning per run when an image is too large for the
/// tag detector.
/// @param img Decoded image.
/// @param warned Set by the first call that warns; later calls print nothing.
static void warnIfImageMayLoseTags(const ManagedImage<uint16_t> &img,
                                   std::atomic<bool> &warned) {
  if (!CalibHelper::imageMayLoseTags(img.w, img.h)) return;
  if (warned.exchange(true)) return;
  std::ostringstream os;
  os << "\nWARNING: images are " << img.w << " x " << img.h
     << ", longer than " << CalibHelper::DETECT_WARN_LONG_SIDE_PX
     << " px on one side. The tag detector may miss tags at this size. "
        "Calibrate on smaller images: for stills, stills_to_euroc.py "
        "--downscale "
     << CalibHelper::detectDownscale(img.w, img.h)
     << " (or the next factor that divides both sides), then "
        "export_mono_intrinsics.py scales the result back to full size.\n";
  std::cerr << os.str() << std::flush;
}

bool cameraImageSizes(VioDataset &dataset,
                      Eigen::aligned_vector<Eigen::Vector2i> &sizes) {
  sizes.assign(dataset.get_num_cams(), Eigen::Vector2i::Zero());
  for (const int64_t t_ns : dataset.get_image_timestamps()) {
    const std::vector<ImageData> img = dataset.get_image_data(t_ns);
    bool full = img.size() == sizes.size();
    for (size_t i = 0; i < std::min(img.size(), sizes.size()); i++) {
      full = full && img[i].img != nullptr;
    }
    for (size_t i = 0; i < std::min(img.size(), sizes.size()); i++) {
      if (img[i].img && (full || sizes[i].isZero())) {
        sizes[i] = Eigen::Vector2i(static_cast<int>(img[i].img->w),
                                   static_cast<int>(img[i].img->h));
      }
    }
    if (full) return true;
  }
  return false;
}

bool calibTopicsMatch(const std::string &folder,
                      const std::vector<std::string> &topics) {
  // WHY: basalt_calibrate keeps an earlier calibration.json when it fails. A
  // failed run for the right camera then left the left camera's intrinsics
  // there, and they were solved against the right camera's images.
  std::ifstream is(folder + CALIB_TOPICS_FILE);
  std::vector<std::string> made_from;
  std::string line;
  while (std::getline(is, line)) {
    if (!line.empty()) made_from.push_back(line);
  }
  // No record: made without --cam-topics, or calibration.json was copied here.
  if (made_from.empty() || made_from == topics) return true;
  std::cerr << "ERROR: the calibration.json in " << folder
            << " was made with --cam-topics";
  for (const std::string &topic : made_from) std::cerr << ' ' << topic;
  std::cerr << " (from " << CALIB_TOPICS_FILE
            << "). Give the same list, or make a new camera calibration with "
               "the list in use."
            << std::endl;
  return false;
}

bool imageSizesMatch(VioDataset &dataset, const Calibration<double> &calib) {
  Eigen::aligned_vector<Eigen::Vector2i> sizes;
  (void)cameraImageSizes(dataset, sizes);  // false still gives each size
  for (size_t i = 0; i < std::min(sizes.size(), calib.resolution.size()); i++) {
    if (sizes[i].isZero() || sizes[i] == calib.resolution[i]) continue;
    std::cerr << "ERROR: calibration.json is for images of "
              << calib.resolution[i][0] << " x " << calib.resolution[i][1]
              << " px, but camera " << i << " of the dataset has "
              << sizes[i][0] << " x " << sizes[i][1] << " px" << std::endl;
    return false;
  }
  return true;
}

/// @brief Say how many images of each camera were skipped for their size.
static void reportSkippedSizes(
    const std::vector<std::atomic<size_t>> &skipped,
    const Eigen::aligned_vector<Eigen::Vector2i> &sizes) {
  BASALT_ASSERT(skipped.size() == sizes.size());
  for (size_t i = 0; i < skipped.size(); i++) {
    if (skipped[i] == 0) continue;
    std::cerr << "ERROR: skipped " << skipped[i] << " image(s) of camera " << i
              << " that are not " << sizes[i][0] << " x " << sizes[i][1]
              << " px; all images of a camera must have one size" << std::endl;
  }
}

void CalibHelper::detectCorners(const VioDatasetPtr &vio_data,
                                const AprilGrid &april_grid,
                                CalibCornerMap &calib_corners,
                                CalibCornerMap &calib_corners_rejected) {
  calib_corners.clear();
  calib_corners_rejected.clear();

  // Limit TBB to use half the available cores to prevent system overload
  unsigned int num_threads = std::max(1u, std::thread::hardware_concurrency() / 2);
  tbb::global_control gc(tbb::global_control::max_allowed_parallelism, num_threads);
  std::cout << "Detecting corners using " << num_threads << " threads..." << std::endl;

  size_t total_frames = vio_data->get_image_timestamps().size();
  std::atomic<size_t> processed_frames{0};

  // WHY: the tag detector merges edge pixels with a tolerance that shrinks as
  // an edge gets longer (Edge::mergeEdges), so on large images long tag edges
  // break up and tags are missed without any error. Checked on every image as
  // it is decoded, so no camera is skipped.
  std::atomic<bool> warned_large{false};

  // WHY: the size of the first full frame is taken for the whole camera, so
  // the corners of an image of another size entered the solve in the wrong
  // pixel scale and moved the focal length, with exit 0.
  Eigen::aligned_vector<Eigen::Vector2i> sizes;
  (void)cameraImageSizes(*vio_data, sizes);  // false still gives each size
  std::vector<std::atomic<size_t>> skipped(sizes.size());

  tbb::parallel_for(
      tbb::blocked_range<size_t>(0, vio_data->get_image_timestamps().size()),
      [&](const tbb::blocked_range<size_t> &r) {
        const int numTags = april_grid.getTagCols() * april_grid.getTagRows();
        ApriltagDetector ad(numTags);

        for (size_t j = r.begin(); j != r.end(); ++j) {
          int64_t timestamp_ns = vio_data->get_image_timestamps()[j];
          const std::vector<ImageData> &img_vec =
              vio_data->get_image_data(timestamp_ns);

          for (size_t i = 0; i < img_vec.size(); i++) {
            if (img_vec[i].img.get()) {
              if (static_cast<int>(img_vec[i].img->w) != sizes[i][0] ||
                  static_cast<int>(img_vec[i].img->h) != sizes[i][1]) {
                skipped[i]++;
                continue;
              }
              warnIfImageMayLoseTags(*img_vec[i].img, warned_large);
              CalibCornerData ccd_good;
              CalibCornerData ccd_bad;
              ad.detectTags(*img_vec[i].img, ccd_good.corners,
                            ccd_good.corner_ids, ccd_good.radii,
                            ccd_bad.corners, ccd_bad.corner_ids, ccd_bad.radii);

              TimeCamId tcid(timestamp_ns, i);

              calib_corners.emplace(tcid, ccd_good);
              calib_corners_rejected.emplace(tcid, ccd_bad);
            }
          }

          // Progress update
          size_t done = ++processed_frames;
          if (done % 100 == 0 || done == total_frames) {
            std::cout << "\r  Progress: " << done << "/" << total_frames
                      << " (" << (100 * done / total_frames) << "%)" << std::flush;
          }
        }
      });

  std::cout << std::endl;  // New line after progress
  reportSkippedSizes(skipped, sizes);
  std::cout << "  Detected corners in " << calib_corners.size() << " images" << std::endl;
}

void CalibHelper::initCamPoses(
    const Calibration<double>::Ptr &calib,
    const Eigen::aligned_vector<Eigen::Vector4d> &aprilgrid_corner_pos_3d,
    CalibCornerMap &calib_corners, CalibInitPoseMap &calib_init_poses) {
  calib_init_poses.clear();

  std::vector<TimeCamId> corners;
  corners.reserve(calib_corners.size());
  for (const auto &kv : calib_corners) {
    corners.emplace_back(kv.first);
  }

  std::cout << "Computing initial poses for " << corners.size() << " frames..." << std::endl;

  size_t refits_kept = 0;
  // Sequential processing (CalibInitPoseMap is now std::unordered_map which handles Eigen alignment)
  for (size_t j = 0; j < corners.size(); ++j) {
    TimeCamId tcid = corners[j];

    // Progress update every 500 frames
    if (j % 500 == 0) {
      std::cout << "  Progress: " << j << "/" << corners.size() << " ("
                << (100 * j / corners.size()) << "%)" << std::endl;
    }

    auto it = calib_corners.find(tcid);
    if (it == calib_corners.end()) {
      continue;
    }

    const CalibCornerData &ccd = it->second;
    if (ccd.corners.empty()) {
      continue;
    }

    CalibInitPoseData cp;
    bool refit_kept = false;
    computeInitialPose(calib, tcid.cam_id, aprilgrid_corner_pos_3d, ccd, cp,
                       &refit_kept);
    if (refit_kept) refits_kept++;
    calib_init_poses[tcid] = cp;
  }

  std::cout << "  Done. Computed " << calib_init_poses.size() << " initial poses." << std::endl;
  // A low count means most poses are raw 4-point RANSAC results.
  std::cout << "  Inlier refit kept for " << refits_kept << " of "
            << calib_init_poses.size() << " poses." << std::endl;
}

bool CalibHelper::initializeIntrinsics(
    const Eigen::aligned_vector<Eigen::Vector2d> &corners,
    const std::vector<int> &corner_ids, const AprilGrid &aprilgrid, int cols,
    int rows, Eigen::Vector4d &init_intr) {
  // First, initialize the image center at the center of the image.

  Eigen::aligned_map<int, Eigen::Vector2d> id_to_corner;
  for (size_t i = 0; i < corner_ids.size(); i++) {
    id_to_corner[corner_ids[i]] = corners[i];
  }

  const double _xi = 1.0;
  const double _cu = cols / 2.0 - 0.5;
  const double _cv = rows / 2.0 - 0.5;

  /// Initialize some temporaries needed.
  double gamma0 = 0.0;
  double minReprojErr = std::numeric_limits<double>::max();

  // Now we try to find a non-radial line to initialize the focal length
  const size_t target_cols = aprilgrid.getTagCols();
  const size_t target_rows = aprilgrid.getTagRows();

  bool success = false;
  for (int tag_corner_offset = 0; tag_corner_offset < 2; tag_corner_offset++)
    for (size_t r = 0; r < target_rows; ++r) {
      // cv::Mat P(target.cols(); 4, CV_64F);

      Eigen::aligned_vector<Eigen::Vector4d> P;

      for (size_t c = 0; c < target_cols; ++c) {
        int tag_offset = (r * target_cols + c) << 2;

        for (int i = 0; i < 2; i++) {
          int corner_id = tag_offset + i + tag_corner_offset * 2;

          // std::cerr << corner_id << " ";

          if (id_to_corner.find(corner_id) != id_to_corner.end()) {
            const Eigen::Vector2d imagePoint = id_to_corner[corner_id];

            double u = imagePoint[0] - _cu;
            double v = imagePoint[1] - _cv;

            P.emplace_back(u, v, 0.5, -0.5 * (square(u) + square(v)));
          }
        }
      }

      // std::cerr << std::endl;

      const int MIN_CORNERS = 8;
      // MIN_CORNERS is an arbitrary threshold for the number of corners
      if (P.size() > MIN_CORNERS) {
        // Resize P to fit with the count of valid points.

        Eigen::Map<Eigen::Matrix4Xd> P_mat((double *)P.data(), 4, P.size());

        // std::cerr << "P_mat\n" << P_mat.transpose() << std::endl;

        Eigen::MatrixXd P_mat_t = P_mat.transpose();

        Eigen::JacobiSVD<Eigen::MatrixXd> svd(
            P_mat_t, Eigen::ComputeThinU | Eigen::ComputeThinV);

        // std::cerr << "U\n" << svd.matrixU() << std::endl;
        // std::cerr << "V\n" << svd.matrixV() << std::endl;
        // std::cerr << "singularValues\n" << svd.singularValues() <<
        // std::endl;

        Eigen::Vector4d C = svd.matrixV().col(3);
        // std::cerr << "C\n" << C.transpose() << std::endl;
        // std::cerr << "P*res\n" << P_mat.transpose() * C << std::endl;

        double t = square(C(0)) + square(C(1)) + C(2) * C(3);
        if (t < 0) {
          continue;
        }

        // check that line image is not radial
        double d = sqrt(1.0 / t);
        double nx = C(0) * d;
        double ny = C(1) * d;
        if (hypot(nx, ny) > 0.95) {
          // std::cerr << "hypot(nx, ny) " << hypot(nx, ny) << std::endl;
          continue;
        }

        double nz = sqrt(1.0 - square(nx) - square(ny));
        double gamma = fabs(C(2) * d / nz);

        Eigen::Matrix<double, 5, 1> calib;
        calib << 0.5 * gamma, 0.5 * gamma, _cu, _cv, 0.5 * _xi;
        // std::cerr << "gamma " << gamma << std::endl;

        UnifiedCamera<double> cam_calib(calib);

        size_t num_inliers;
        Sophus::SE3d T_target_camera;
        if (!estimateTransformation(cam_calib, corners, corner_ids,
                                    aprilgrid.aprilgrid_corner_pos_3d,
                                    T_target_camera, num_inliers)) {
          continue;
        }

        double reprojErr = 0.0;
        size_t numReprojected = computeReprojectionError(
            cam_calib, corners, corner_ids, aprilgrid.aprilgrid_corner_pos_3d,
            T_target_camera, reprojErr);

        // std::cerr << "numReprojected " << numReprojected << " reprojErr "
        //          << reprojErr / numReprojected << std::endl;

        if (numReprojected > MIN_CORNERS) {
          double avgReprojErr = reprojErr / numReprojected;

          if (avgReprojErr < minReprojErr) {
            minReprojErr = avgReprojErr;
            gamma0 = gamma;
            success = true;
          }
        }

      }  // If this observation has enough valid corners
    }    // For each row in the image.

  if (success) init_intr << 0.5 * gamma0, 0.5 * gamma0, _cu, _cv;

  return success;
}

bool CalibHelper::initializeIntrinsicsPinhole(
    const std::vector<CalibCornerData *> pinhole_corners,
    const AprilGrid &aprilgrid, int cols, int rows,
    Eigen::Vector4d &init_intr) {
  // First, initialize the image center at the center of the image.

  const double _cu = cols / 2.0 - 0.5;
  const double _cv = rows / 2.0 - 0.5;

  // Z. Zhang, A Flexible New Technique for Camera Calibration, PAMI 2000

  size_t nImages = pinhole_corners.size();

  //  Eigen::MatrixXd A(2 * nImages, 2);
  //  Eigen::VectorXd b(2 * nImages);

  Eigen::MatrixXd A(nImages * 2, 2);
  Eigen::VectorXd b(nImages * 2, 1);

  int i = 0;

  for (const CalibCornerData *ccd : pinhole_corners) {
    const auto &corners = ccd->corners;
    const auto &corner_ids = ccd->corner_ids;

    std::vector<cv::Point2f> M(corners.size()), imagePoints(corners.size());
    for (size_t j = 0; j < corners.size(); ++j) {
      M.at(j) =
          cv::Point2f(aprilgrid.aprilgrid_corner_pos_3d[corner_ids[j]][0],
                      aprilgrid.aprilgrid_corner_pos_3d[corner_ids[j]][1]);

      //    std::cout << "corner "
      //              <<
      //              aprilgrid.aprilgrid_corner_pos_3d[corner_ids[j]].transpose()
      //              << std::endl;

      imagePoints.at(j) = cv::Point2f(corners[j][0], corners[j][1]);
    }

    cv::Mat H = cv::findHomography(M, imagePoints);

    if (H.empty()) return false;

    // std::cout << H << std::endl;

    H.at<double>(0, 0) -= H.at<double>(2, 0) * _cu;
    H.at<double>(0, 1) -= H.at<double>(2, 1) * _cu;
    H.at<double>(0, 2) -= H.at<double>(2, 2) * _cu;
    H.at<double>(1, 0) -= H.at<double>(2, 0) * _cv;
    H.at<double>(1, 1) -= H.at<double>(2, 1) * _cv;
    H.at<double>(1, 2) -= H.at<double>(2, 2) * _cv;

    double h[3], v[3], d1[3], d2[3];
    double n[4] = {0, 0, 0, 0};

    for (int j = 0; j < 3; ++j) {
      double t0 = H.at<double>(j, 0);
      double t1 = H.at<double>(j, 1);
      h[j] = t0;
      v[j] = t1;
      d1[j] = (t0 + t1) * 0.5;
      d2[j] = (t0 - t1) * 0.5;
      n[0] += t0 * t0;
      n[1] += t1 * t1;
      n[2] += d1[j] * d1[j];
      n[3] += d2[j] * d2[j];
    }

    for (int j = 0; j < 4; ++j) {
      n[j] = 1.0 / sqrt(n[j]);
    }

    for (int j = 0; j < 3; ++j) {
      h[j] *= n[0];
      v[j] *= n[1];
      d1[j] *= n[2];
      d2[j] *= n[3];
    }

    A(i * 2, 0) = h[0] * v[0];
    A(i * 2, 1) = h[1] * v[1];
    A(i * 2 + 1, 0) = d1[0] * d2[0];
    A(i * 2 + 1, 1) = d1[1] * d2[1];
    b(i * 2, 0) = -h[2] * v[2];
    b(i * 2 + 1, 0) = -d1[2] * d2[2];

    i++;
  }

  Eigen::Vector2d f = (A.transpose() * A).ldlt().solve(A.transpose() * b);

  double fx = sqrt(fabs(1.0 / f(0)));
  double fy = sqrt(fabs(1.0 / f(1)));

  init_intr << fx, fy, _cu, _cv;

  return true;
}

void CalibHelper::computeInitialPose(
    const Calibration<double>::Ptr &calib, size_t cam_id,
    const Eigen::aligned_vector<Eigen::Vector4d> &aprilgrid_corner_pos_3d,
    const CalibCornerData &cd, CalibInitPoseData &cp, bool *refit_kept) {
  if (refit_kept != nullptr) *refit_kept = false;
  // Check corner count
  if (cd.corners.size() < 8) {
    cp.num_inliers = 0;
    return;
  }

  // Validate cam_id
  if (cam_id >= calib->intrinsics.size()) {
    std::cerr << "ERROR: cam_id " << cam_id << " exceeds intrinsics size "
              << calib->intrinsics.size() << std::endl;
    cp.num_inliers = 0;
    return;
  }

  bool success = false;
  size_t num_inliers = 0;

  try {
    std::visit(
        [&](const auto &cam) {
          Sophus::SE3d T_target_camera;
          success = estimateTransformation(cam, cd.corners, cd.corner_ids,
                                           aprilgrid_corner_pos_3d, cp.T_a_c,
                                           num_inliers, refit_kept);
        },
        calib->intrinsics[cam_id].variant);
  } catch (const std::exception& e) {
    std::cerr << "ERROR: Exception in estimateTransformation for camera " << cam_id
              << ": " << e.what() << std::endl;
    cp.num_inliers = 0;
    return;
  }

  if (success) {
    try {
      Eigen::Matrix4d T_c_a_init = cp.T_a_c.inverse().matrix();

      std::vector<bool> proj_success;
      calib->intrinsics[cam_id].project(aprilgrid_corner_pos_3d, T_c_a_init,
                                        cp.reprojected_corners, proj_success);

      cp.num_inliers = num_inliers;
    } catch (const std::exception& e) {
      std::cerr << "ERROR: Exception during projection for camera " << cam_id
                << ": " << e.what() << std::endl;
      cp.num_inliers = 0;
    }
  } else {
    cp.num_inliers = 0;
  }
}

size_t CalibHelper::computeReprojectionError(
    const UnifiedCamera<double> &cam_calib,
    const Eigen::aligned_vector<Eigen::Vector2d> &corners,
    const std::vector<int> &corner_ids,
    const Eigen::aligned_vector<Eigen::Vector4d> &aprilgrid_corner_pos_3d,
    const Sophus::SE3d &T_target_camera, double &error) {
  size_t num_projected = 0;
  error = 0;

  Eigen::Matrix4d T_camera_target = T_target_camera.inverse().matrix();

  for (size_t i = 0; i < corners.size(); i++) {
    Eigen::Vector4d p_cam =
        T_camera_target * aprilgrid_corner_pos_3d[corner_ids[i]];
    Eigen::Vector2d res;
    cam_calib.project(p_cam, res);
    res -= corners[i];

    num_projected++;
    error += res.norm();
  }

  return num_projected;
}
namespace {

/// A loaded quaternion further than this from unit length is not a rotation.
constexpr double UNIT_NORM_TOL = 1e-3;

/// @brief Finite, with a unit quaternion.
bool isPose(const Sophus::SE3d &T) {
  return T.params().allFinite() &&
         std::abs(T.unit_quaternion().norm() - 1.0) < UNIT_NORM_TOL;
}

}  // namespace

bool calibIsUsable(const Calibration<double> &calib) {
  if (calib.intrinsics.empty() ||
      calib.T_i_c.size() != calib.intrinsics.size()) {
    return false;
  }
  for (const auto &cam : calib.intrinsics) {
    const auto p = cam.getParam();
    // WHY: inf passes "> 0", so finite is checked on its own.
    if (!p.allFinite() || !(p[0] > 0 && p[1] > 0)) return false;
  }
  // WHY: cereal stores the four quaternion values as they are in the file, and
  // Sophus then uses a hand-edited one as a rotation that also scales.
  return std::all_of(calib.T_i_c.begin(), calib.T_i_c.end(), isPose);
}

bool isCameraImuResult(const Calibration<double> &calib) {
  BASALT_ASSERT(calibIsUsable(calib));  // log() ends the program otherwise
  constexpr double TOLERANCE = 1e-9;  // the camera step writes exact values
  return calib.T_i_c[0].log().norm() > TOLERANCE;
}

size_t dropForeignCorners(CalibCornerMap &corners,
                          const std::vector<int64_t> &timestamps,
                          size_t num_cams, size_t grid_size) {
  const std::unordered_set<int64_t> known(timestamps.begin(),
                                          timestamps.end());
  CalibCornerMap kept;
  size_t dropped = 0;
  for (const auto &kv : corners) {
    const CalibCornerData &cd = kv.second;
    bool ok = known.count(kv.first.frame_id) > 0 &&
              kv.first.cam_id < num_cams &&
              cd.corners.size() == cd.corner_ids.size() &&
              cd.corners.size() == cd.radii.size();
    for (size_t i = 0; ok && i < cd.corners.size(); i++) {
      ok = cd.corners[i].allFinite() && std::isfinite(cd.radii[i]) &&
           (grid_size == 0 ||
            (cd.corner_ids[i] >= 0 &&
             static_cast<size_t>(cd.corner_ids[i]) < grid_size));
    }
    if (ok) {
      kept.emplace(kv.first, cd);
    } else {
      dropped++;
    }
  }
  if (dropped > 0) corners.swap(kept);
  return dropped;
}

size_t dropForeignPoses(CalibInitPoseMap &poses,
                        const std::vector<int64_t> &timestamps,
                        size_t num_cams) {
  const std::unordered_set<int64_t> known(timestamps.begin(),
                                          timestamps.end());
  size_t dropped = 0;
  for (auto it = poses.begin(); it != poses.end();) {
    if (known.count(it->first.frame_id) > 0 && it->first.cam_id < num_cams &&
        isPose(it->second.T_a_c)) {
      ++it;
    } else {
      it = poses.erase(it);
      dropped++;
    }
  }
  return dropped;
}

bool rotationFromRates(const Eigen::aligned_vector<Eigen::Vector3d> &from,
                       const Eigen::aligned_vector<Eigen::Vector3d> &to,
                       Eigen::Matrix3d &R_to_from) {
  BASALT_ASSERT(from.size() == to.size());
  constexpr size_t MIN_PAIRS = 3;  // a 3x3 fit needs three
  if (from.size() < MIN_PAIRS) {
    std::cerr << "ERROR: only " << from.size()
              << " usable rotation rate pair(s); at least " << MIN_PAIRS
              << " are needed" << std::endl;
    return false;
  }

  //  R * from = to
  //  R * from * from.T = to * from.T
  //  R = to * from.T * (from * from.T)^-1
  const auto cols = static_cast<Eigen::Index>(from.size());
  Eigen::Matrix<double, 3, Eigen::Dynamic> from_m(3, cols);
  Eigen::Matrix<double, 3, Eigen::Dynamic> to_m(3, cols);
  for (size_t i = 0; i < from.size(); i++) {
    from_m.col(static_cast<Eigen::Index>(i)) = from[i];
    to_m.col(static_cast<Eigen::Index>(i)) = to[i];
  }
  if (!from_m.allFinite() || !to_m.allFinite()) {
    std::cerr << "ERROR: a rotation rate is not finite" << std::endl;
    return false;
  }

  // WHY: with rotation about one or two axes the matrix inverted below is
  // singular. The result was NaN, which aborts in Sophus, or an arbitrary
  // rotation about the missing axis.
  constexpr double MIN_AXIS_RATIO = 0.01;  // weakest over strongest axis
  const auto turns_about_all_axes = [](const Eigen::Matrix3d &cov) {
    const Eigen::Vector3d power =
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(cov).eigenvalues();
    return power[0] > MIN_AXIS_RATIO * MIN_AXIS_RATIO * power[2];
  };
  const Eigen::Matrix3d cov = from_m * from_m.transpose();
  // WHY: only the first set was checked. A gyro that reads zero throughout
  // gave a half turn and success.
  if (!turns_about_all_axes(cov) ||
      !turns_about_all_axes(to_m * to_m.transpose())) {
    std::cerr << "ERROR: the recording does not rotate about all three axes, "
                 "or the gyro did not record it, so the rotation to the IMU "
                 "cannot be found"
              << std::endl;
    return false;
  }
  const Eigen::Matrix3d raw = to_m * from_m.transpose() * cov.inverse();
  R_to_from = Eigen::AngleAxisd(raw).toRotationMatrix();
  return R_to_from.allFinite();
}

double imuRateHz(const Eigen::aligned_vector<GyroData> &gyro) {
  constexpr size_t MAX_GAPS = 100;
  constexpr double AGREE_RATIO = 1.5;
  if (gyro.size() < 2) return 0;
  const auto mean_gap = [&gyro](size_t first, size_t gaps) {
    return 1e-9 *
           static_cast<double>(gyro[first + gaps].timestamp_ns -
                               gyro[first].timestamp_ns) /
           static_cast<double>(gaps);
  };
  const double dt = mean_gap(0, std::min(MAX_GAPS, gyro.size() - 1));

  // WHY: one wrong stamp at either end of the first 101 samples moved the mean
  // gap by any amount, and the rate scales the IMU noise in the solver. The
  // median gap is no substitute: an IMU read in bursts has mostly short gaps
  // and a few long ones. A wrong stamp spoils two of the windows below. Bursts
  // of up to about 100 samples have a long gap in every window.
  const size_t window = std::min(MAX_GAPS, std::max<size_t>(1, gyro.size() / 2));
  std::vector<double> means;
  means.reserve(gyro.size() - window);
  for (size_t i = 0; i + window < gyro.size(); i++) {
    means.emplace_back(mean_gap(i, window));
  }
  BASALT_ASSERT(!means.empty());
  const auto mid =
      means.begin() + static_cast<std::ptrdiff_t>(means.size() / 2);
  std::nth_element(means.begin(), mid, means.end());
  const double typical = *mid;
  if (!(typical > 0)) return 0;
  const bool agree = dt < AGREE_RATIO * typical && typical < AGREE_RATIO * dt;
  return 1.0 / (agree ? dt : typical);
}

namespace {

/// @brief Rename a file to the first free name of file.old, file.old2, ...
/// @return false when that failed; says so either way.
bool moveAside(const std::string &file) {
  constexpr int MAX_OLD = 1000;
  std::error_code ec;
  std::string target = file + ".old";
  for (int i = 2; i < MAX_OLD && fs::exists(target, ec); i++) {
    target = file + ".old" + std::to_string(i);
  }
  if (fs::exists(target, ec)) {
    ec = std::make_error_code(std::errc::file_exists);
  } else {
    fs::rename(file, target, ec);
  }
  std::cerr << (ec ? "ERROR: " : "WARNING: ") << file
            << " is from an earlier save; "
            << (ec ? "it could not be renamed: " + ec.message()
                   : "renamed to " + target)
            << std::endl;
  return !ec;
}

constexpr const char *RUNS_FOLDER = "runs/";
constexpr const char *UNFINISHED = ".tmp";
constexpr size_t STAMP_DIGITS = 14;  // yyyymmddhhmmss
constexpr uint64_t MAX_STAMP = 99999999999999;

/// @brief Names in a folder, sorted. @return false when it cannot be read; a
/// folder that does not exist has no names.
bool namesIn(const std::string &folder, std::vector<std::string> &names) {
  names.clear();
  std::error_code ec;
  fs::directory_iterator it(folder, ec);
  if (ec == std::errc::no_such_file_or_directory) return true;
  // A range-for would throw on an error after the first entry.
  while (!ec && it != fs::directory_iterator()) {
    names.push_back(it->path().filename().string());
    it.increment(ec);
  }
  std::sort(names.begin(), names.end());
  return !ec;
}

/// @brief Stamp at the start of a name in runs/, or 0 when it has none.
uint64_t stampOf(const std::string &name) {
  if (name.size() <= STAMP_DIGITS || name[STAMP_DIGITS] != '_' ||
      !std::all_of(name.begin(), name.begin() + STAMP_DIGITS,
                   [](unsigned char c) { return std::isdigit(c) != 0; })) {
    return 0;
  }
  return std::stoull(name.substr(0, STAMP_DIGITS));
}

/// @brief Whether a name in runs/ is that of a finished run of a step.
bool isRunOf(const std::string &name, const std::string &step) {
  return stampOf(name) > 0 && name.substr(STAMP_DIGITS + 1) == step;
}

/// @brief Newest run of a step whose calibration.json has this content.
/// @param runs the runs folder, ending in a separator.
/// @param names names in runs, sorted.
/// @return its name, or an empty string when there is none.
std::string runWithResult(const std::string &runs,
                          const std::vector<std::string> &names,
                          const std::string &step, const std::string &text) {
  std::string saved;
  for (auto name = names.rbegin(); name != names.rend(); ++name) {
    if (isRunOf(*name, step) &&
        readWholeFile(runs + *name + "/calibration.json", saved) &&
        saved == text) {
      return *name;
    }
  }
  return "";
}

/// @brief Whether a file in the result folder can be replaced or made.
/// @return false after printing an error.
bool canReplace(const std::string &result_folder, const std::string &name) {
  const std::string path = result_folder + name;
  std::string reason;
  std::error_code ec;
  if (fs::exists(path, ec) && !fs::is_regular_file(path, ec)) {
    reason = "not a regular file";
  } else if (fs::exists(path, ec) && ::access(path.c_str(), W_OK) != 0) {
    reason = "it is read-only";
  } else if (fs::is_symlink(path, ec)) {
    // A link is followed, also to a file that is not there yet, and a kept
    // result is never changed.
    const fs::path run =
        fs::weakly_canonical(PendingFile(path).target().parent_path(), ec);
    if (fs::equivalent(run.parent_path(), result_folder + RUNS_FOLDER, ec)) {
      reason = "it is a link into runs/";
    }
  }
  if (reason.empty()) return true;
  std::cerr << "ERROR: cannot write " << path << ": " << reason << std::endl;
  return false;
}

}  // namespace

bool saveCalibFiles(const std::string &folder, const Calibration<double> &calib,
                    const std::string &yaml) {
  const bool json_written =
      replaceFile(folder + "calibration.json", [&calib](std::ofstream &os) {
        // The archive writes its last bytes when it goes out of scope.
        cereal::JSONOutputArchive archive(os);
        archive(calib);
      });
  if (!json_written || yaml.empty()) return json_written;
  return replaceFile(folder + "calibration.yaml",
                     [&yaml](std::ofstream &os) { os << yaml; });
}

std::string jsonEscaped(const std::string &text) {
  std::ostringstream os;
  for (const char c : text) {
    const auto byte = static_cast<unsigned char>(c);
    if (c == '"' || c == '\\') {
      os << '\\' << c;
    } else if (byte < 0x20) {
      os << "\\u" << std::hex << std::setw(4) << std::setfill('0')
         << static_cast<int>(byte) << std::dec;
    } else {
      os << c;
    }
  }
  return os.str();
}

RunFolder::RunFolder(const std::string &result_folder, const std::string &step)
    : result_folder_(result_folder), step_(step) {
  BASALT_ASSERT(!result_folder.empty() && result_folder.back() == '/');
  BASALT_ASSERT(!step.empty());
}

RunFolder::~RunFolder() {
  if (path_.empty() || kept_) return;
  std::error_code ec;
  (void)fs::remove_all(path_, ec);  // best effort, its name says unfinished
  // Fails, as it should, when another run is in it.
  (void)fs::remove(result_folder_ + RUNS_FOLDER, ec);
}

bool RunFolder::create(std::time_t now) {
  BASALT_ASSERT(path_.empty());
  std::tm local{};
  char text[STAMP_DIGITS + 1] = "";
  if (::localtime_r(&now, &local) == nullptr ||
      std::strftime(text, sizeof(text), "%Y%m%d%H%M%S", &local) !=
          STAMP_DIGITS) {
    std::cerr << "ERROR: the clock gives no usable time for a run folder"
              << std::endl;
    return false;
  }
  const std::string runs = result_folder_ + RUNS_FOLDER;
  std::vector<std::string> names;
  if (!namesIn(runs, names)) {
    std::cerr << "ERROR: cannot read " << runs << std::endl;
    return false;
  }
  // WHY: two saves in one second, or a clock set back, would reuse a name or
  // sort a new run before an older one. The number after the newest is free;
  // it need not be a real time.
  uint64_t stamp = std::stoull(text);
  for (const std::string &name : names) {
    stamp = std::max(stamp, stampOf(name) + 1);
  }
  if (stamp > MAX_STAMP) {
    std::cerr << "ERROR: " << runs << " has a folder named " << MAX_STAMP
              << "_..., so no later name is free; rename it" << std::endl;
    return false;
  }

  final_path_ = runs + std::to_string(stamp) + "_" + step_;
  const std::string unfinished = final_path_ + UNFINISHED;
  std::error_code ec;
  (void)fs::create_directory(runs, ec);
  if (!ec && !fs::create_directory(unfinished, ec) && !ec) {
    ec = std::make_error_code(std::errc::file_exists);
  }
  if (ec) {
    std::cerr << "ERROR: cannot make " << unfinished << ": " << ec.message()
              << std::endl;
    return false;
  }
  path_ = unfinished + "/";
  return true;
}

std::vector<std::string> RunFolder::fileNames() const {
  std::vector<std::string> names;
  if (!namesIn(path_, names) ||
      !std::binary_search(names.begin(), names.end(), "calibration.json")) {
    std::cerr << "ERROR: no complete calibration in " << path_ << std::endl;
    names.clear();
  }
  return names;
}

bool RunFolder::keep() {
  BASALT_ASSERT(!path_.empty() && !kept_);
  if (fileNames().empty()) return false;
  std::error_code ec;
  fs::rename(path_, final_path_, ec);
  if (ec) {
    std::cerr << "ERROR: cannot rename " << path_ << ": " << ec.message()
              << "; nothing saved" << std::endl;
    return false;
  }
  path_ = final_path_ + "/";
  kept_ = true;
  return true;
}

bool RunFolder::prepareCopies(const std::vector<std::string> &names,
                              std::deque<PendingFile> &copies) const {
  for (const std::string &name : names) {
    std::string text;
    if (!readWholeFile(path_ + name, text)) {
      std::cerr << "ERROR: cannot read back " << path_ << name << std::endl;
      return false;
    }
    if (!canReplace(result_folder_, name)) return false;
    copies.emplace_back(result_folder_ + name);
    if (!copies.back().write([&text](std::ofstream &os) { os << text; })) {
      return false;
    }
  }
  return true;
}

bool RunFolder::removeReplaced(const std::vector<std::string> &replaced,
                               const std::vector<std::string> &names) const {
  for (const std::string &name : replaced) {
    std::error_code ec;
    // A copy goes to the file a link points at, so the link has to stay.
    if (std::binary_search(names.begin(), names.end(), name) &&
        fs::is_symlink(result_folder_ + name, ec)) {
      continue;
    }
    (void)fs::remove(result_folder_ + name, ec);
    if (ec) {
      std::cerr << "ERROR: cannot remove " << result_folder_ << name << ": "
                << ec.message() << std::endl;
      return false;
    }
  }
  return true;
}

bool RunFolder::finish(const std::vector<std::string> &replaced) {
  BASALT_ASSERT(!path_.empty() && !kept_);
  const std::vector<std::string> names = fileNames();
  if (names.empty()) return false;

  // WHY: calibration.json was replaced before calibration.yaml was tried. A
  // full disk destroyed the camera result the IMU stage had started from, and
  // a YAML error left a new JSON beside an old YAML.
  std::deque<PendingFile> copies;
  if (!prepareCopies(names, copies)) return false;
  for (const std::string &name : replaced) {
    if (!canReplace(result_folder_, name)) return false;
  }
  // WHY: a save without YAML left the calibration.yaml of an older save beside
  // the new JSON, and the node reads the YAML. It is moved aside, not removed.
  const std::string old_yaml = result_folder_ + "calibration.yaml";
  std::error_code ec;
  const bool has_old_yaml =
      !std::binary_search(names.begin(), names.end(), "calibration.yaml") &&
      fs::exists(old_yaml, ec);
  if (has_old_yaml && !canReplace(result_folder_, "calibration.yaml")) {
    return false;
  }
  if (!keep()) return false;

  // WHY: the old records say which topics calibration.json was made with and
  // how its run ended. They go first, because a program stopped in between
  // would leave them beside a calibration they do not describe. The status
  // files sort last, so a new one appears once the rest is in place.
  bool copied = removeReplaced(replaced, names);
  for (PendingFile &copy : copies) copied = copied && copy.commit();
  if (copied && has_old_yaml) copied = moveAside(old_yaml);
  if (!copied) {
    std::cerr << "ERROR: " << result_folder_
              << " does not hold all of this result; all of it is in " << path_
              << std::endl;
    return false;
  }
  for (const char *name : {"calibration.json", "calibration.yaml"}) {
    if (!std::binary_search(names.begin(), names.end(), name)) continue;
    std::cout << "Saved calibration in " << result_folder_ << name << std::endl;
  }
  std::cout << "This result is also kept in " << path_ << std::endl;
  return true;
}

bool resultFolderIsWritable(const std::string &result_folder) {
  BASALT_ASSERT(!result_folder.empty());
  if (::access(result_folder.c_str(), W_OK | X_OK) != 0) {
    std::cerr << "ERROR: " << result_folder << ": the folder cannot be written"
              << std::endl;
    return false;
  }
  RunFolder trial(result_folder, "trial");  // removed again at the end
  if (!trial.create(std::time(nullptr))) return false;
  const std::vector<std::string> results = {
      "calibration.json", "calibration.yaml", CALIB_TOPICS_FILE,
      REPORT_FILE,        CAMERA_STATUS_FILE, IMU_STATUS_FILE};
  return std::all_of(results.begin(), results.end(),
                     [&result_folder](const std::string &name) {
                       return canReplace(result_folder, name);
                     });
}

bool cameraResultFolder(const std::string &result_folder, std::string &folder) {
  folder = result_folder;
  const std::string runs = result_folder + RUNS_FOLDER;
  std::vector<std::string> names;
  if (!namesIn(runs, names)) {
    std::cerr << "ERROR: cannot read " << runs << std::endl;
    return false;
  }
  std::string current;
  if (!readWholeFile(result_folder + "calibration.json", current) ||
      names.empty()) {
    return true;
  }
  const std::string camera = runWithResult(runs, names, "camera", current);
  if (!camera.empty()) {
    folder = runs + camera + "/";
    return true;
  }
  const std::string imu = runWithResult(runs, names, "imu", current);
  if (imu.empty()) {
    std::cout << "The calibration.json in " << result_folder
              << " is none of the results kept in " << runs
              << "; it is used as it is" << std::endl;
    return true;
  }
  // WHY: a second camera-IMU step started from the result of the first, with
  // its time offset and any intrinsics it had changed.
  std::string status;
  (void)readWholeFile(runs + imu + "/" + IMU_STATUS_FILE, status);
  for (const std::string &name : names) {
    if (!isRunOf(name, "camera") ||
        status.find("/" + name + "/calibration.json") == std::string::npos) {
      continue;
    }
    folder = runs + name + "/";
    std::cout << "The calibration.json in " << result_folder
              << " is the camera-IMU result " << imu
              << "; using the camera calibration it started from, " << folder
              << std::endl;
    return true;
  }
  std::cerr << "ERROR: the calibration.json in " << result_folder
            << " is the camera-IMU result " << imu
            << ", and the camera run it started from is not in " << runs
            << ". Run the camera calibration again, or copy a camera "
               "calibration.json there."
            << std::endl;
  return false;
}

}  // namespace basalt
