/**
 * @file calib_web_assets.h
 * @brief The calibration app's page, styles, scripts and font, built into
 * the program by cmake/embed_web.cmake.
 */
#pragma once

#include <cstddef>
#include <string>

namespace basalt {

/// @brief One embedded file of src/calibration/web.
struct WebAsset {
  const char *name;           ///< path below the web folder, e.g. "app.js"
  const char *type;           ///< Content-Type
  const unsigned char *data;  ///< bytes, size of them
  size_t size;                ///< byte count
};

/// @brief The embedded file of that path, or nullptr.
const WebAsset *findWebAsset(const std::string &name);

}  // namespace basalt
