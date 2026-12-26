/**
 * @file calib_browse.h
 * @brief Folder listing, recording and grid inspection, and result summaries
 * for the browser app. Each returns names, sizes, types and the fields of
 * recordings, grids and results, never the content of other files.
 */
#pragma once

#include <string>

#include <nlohmann/json.hpp>

namespace basalt {

/// Entries returned by one listing; a larger folder is cut and says so.
inline constexpr size_t MAX_LIST_ENTRIES = 5000;

/**
 * @brief List a folder for the page's folder browser.
 * @param path folder to list; links are resolved first.
 * @param[out] error why it cannot be listed.
 * @return {"path", "parent", "entries": [{"name", "kind", "size"}],
 * "truncated"}, or null with error set. kind is one of "dir", "bag" (a ROS 2
 * bag folder), "euroc" (a EuRoC folder), "mcap", "db3", "grid" (a JSON file
 * named aprilgrid*), "file".
 */
nlohmann::json listFolder(const std::string &path, std::string &error);

/**
 * @brief Describe a recording without reading its images.
 * @param path a .mcap or .db3 file, a bag folder or a EuRoC folder.
 * @param[out] error why it is not a recording this app can read.
 * @return {"path", "dataset_type", "kind", "size_bytes", "duration_s",
 * "image_topics": [{"name", "type", "count", "usable", "why"}],
 * "imu_topic", "imu_count", "has_imu"}, or null with error set.
 */
nlohmann::json inspectRecording(const std::string &path, std::string &error);

/// @brief True when the recording has IMU samples.
/// @param path the --dataset-path.
/// @param dataset_type the --dataset-type.
bool recordingHasImu(const std::string &path, const std::string &dataset_type);

/**
 * @brief Read an AprilGrid description.
 * @param path a grid JSON file.
 * @param[out] error why it is not a grid.
 * @return {"path", "tag_cols", "tag_rows", "tag_size_mm", "tag_spacing"},
 * or null with error set.
 */
nlohmann::json readGridInfo(const std::string &path, std::string &error);

/**
 * @brief The numbers of a calibration.json the results table shows.
 * @param path a calibration.json.
 * @return {"cameras": [{"type", "resolution", "intrinsics"}],
 * "baseline_mm", "T_imu_cam_mm": [[x, y, z]], "cam_time_offset_ns"}, or
 * null when it cannot be read.
 */
nlohmann::json summarizeCalibration(const std::string &path);

/// @brief Training error of each camera, from a per-image reprojection
/// report.
/// @param path the report file.
/// @return one entry per camera, by camera number: "frames" (images the
/// solve used), "corners" (their corners that count, without rejected ones)
/// and "mean_px" (mean error over those corners, null when there are none).
/// An empty array for a report without rows. Null when the file is missing,
/// larger than a report can be, or has not the columns of a report. Rows
/// that are not a report's are left out.
nlohmann::json summarizeReport(const std::string &path);

/// @brief The image topics a camera result was made from, one per camera.
/// @param path the result's topics file.
/// @return the names in camera order; empty when the file is missing, as
/// for a result made without a topic list.
nlohmann::json summarizeTopics(const std::string &path);

/// @brief Check a result folder before a run: it exists or can be made, and
/// is writable.
/// @param path the folder.
/// @param[out] error why not.
bool resultFolderUsable(const std::string &path, std::string &error);

}  // namespace basalt
