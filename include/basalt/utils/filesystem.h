#pragma once

// Check for feature test macro for <filesystem>
#if defined(__cpp_lib_filesystem)
#define INCLUDE_STD_FILESYSTEM_EXPERIMENTAL 0

// Check for feature test macro for <experimental/filesystem>
#elif defined(__cpp_lib_experimental_filesystem)
#define INCLUDE_STD_FILESYSTEM_EXPERIMENTAL 1

// We can't check if headers exist...
// Let's assume experimental to be safe
#elif !defined(__has_include)
#define INCLUDE_STD_FILESYSTEM_EXPERIMENTAL 1

// Check if the header "<filesystem>" exists
#elif __has_include(<filesystem>)

// If we're compiling on Visual Studio and are not compiling with C++17, we need
// to use experimental
#ifdef _MSC_VER

// Check and include header that defines "_HAS_CXX17"
#if __has_include(<yvals_core.h>)
#include <yvals_core.h>

// Check for enabled C++17 support
#if defined(_HAS_CXX17) && _HAS_CXX17
// We're using C++17, so let's use the normal version
#define INCLUDE_STD_FILESYSTEM_EXPERIMENTAL 0
#endif
#endif

// If the marco isn't defined yet, that means any of the other VS specific
// checks failed, so we need to use experimental
#ifndef INCLUDE_STD_FILESYSTEM_EXPERIMENTAL
#define INCLUDE_STD_FILESYSTEM_EXPERIMENTAL 1
#endif

// Not on Visual Studio. Let's use the normal version
#else  // #ifdef _MSC_VER
#define INCLUDE_STD_FILESYSTEM_EXPERIMENTAL 0
#endif

// Check if the header "<filesystem>" exists
#elif __has_include(<experimental/filesystem>)
#define INCLUDE_STD_FILESYSTEM_EXPERIMENTAL 1

// Fail if neither header is available with a nice error message
#else
#error Could not find system header "<filesystem>" or "<experimental/filesystem>"
#endif

// We priously determined that we need the exprimental version
#if INCLUDE_STD_FILESYSTEM_EXPERIMENTAL
#include <experimental/filesystem>

namespace basalt {
namespace fs = std::experimental::filesystem;
}

// We have a decent compiler and can use the normal version
#else
#include <filesystem>

namespace basalt {
namespace fs = std::filesystem;
}

#endif

#include <unistd.h>

#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <system_error>

namespace basalt {

/// @brief A file written in full beside its target, then renamed over it.
///
/// Until commit() returns true the target is as it was. A target that is a
/// symbolic link is followed. The unfinished file, the target's name with
/// ".tmp" added, is removed when the object goes out of scope. Not for two
/// writers of one target at the same time.
class PendingFile {
 public:
  /// @param path the file to create or replace.
  explicit PendingFile(const std::string& path) : path_(path), target_(path) {
    // WHY: a rename replaces a link itself, so a calibration.json linked to a
    // shared file would be cut off from it without a word. Followed by hand
    // because weakly_canonical stops at a link whose file does not exist yet.
    constexpr int MAX_LINKS = 16;
    std::error_code ec;
    for (int i = 0; i < MAX_LINKS && fs::is_symlink(target_, ec); i++) {
      const fs::path next = fs::read_symlink(target_, ec);
      if (ec) break;
      target_ = next.is_absolute() ? next : target_.parent_path() / next;
    }
  }
  ~PendingFile() { discard(); }
  PendingFile(const PendingFile&) = delete;
  PendingFile& operator=(const PendingFile&) = delete;

  /// @brief Write the whole content. Prints an error when it cannot.
  /// @param fill callable taking a std::ofstream&; it may throw a
  /// std::exception, which counts as a failed write.
  /// @return false when the target exists and is not a writable regular file,
  /// or the content could not be written.
  template <class FillFn>
  [[nodiscard]] bool write(FillFn&& fill) {
    std::error_code ec;
    if (fs::exists(target_, ec)) {
      if (!fs::is_regular_file(target_, ec)) return fail("not a regular file");
      // WHY: a rename needs write access to the folder only, so without this
      // a calibration the user made read-only would be replaced.
      if (::access(target_.c_str(), W_OK) != 0) return fail("it is read-only");
    }
    started_ = true;
    try {
      std::ofstream os(tmpPath(), std::ios::binary);
      if (!os) return fail("the folder cannot be written");
      fill(os);
      os.close();
      written_ = !os.fail();
    } catch (const std::exception& e) {
      return fail(e.what());
    }
    return written_ ? true : fail("the write stopped short; is the disk full?");
  }

  /// @brief Put the written file in place of the target.
  /// @return false after printing an error, with the target as it was, when
  /// write() did not succeed or the rename failed.
  [[nodiscard]] bool commit() {
    if (!written_) return fail("nothing was written");
    std::error_code ec;
    fs::rename(tmpPath(), target_, ec);
    if (ec) return fail(ec.message());
    started_ = false;
    written_ = false;
    return true;
  }

  /// @brief The file that is written: path with symbolic links followed.
  const fs::path& target() const { return target_; }

 private:
  fs::path tmpPath() const { return target_.string() + ".tmp"; }

  bool fail(const std::string& reason) {
    std::cerr << "ERROR: cannot write " << path_ << ": " << reason << std::endl;
    discard();
    return false;
  }

  void discard() {
    if (!started_) return;
    std::error_code ec;
    (void)fs::remove(tmpPath(), ec);  // best effort, the target is untouched
    started_ = false;
    written_ = false;
  }

  std::string path_;      //!< as given, for messages
  fs::path target_;       //!< path_ with a symbolic link followed
  bool started_ = false;  //!< the unfinished file may exist
  bool written_ = false;  //!< the unfinished file is complete
};

/// @brief Write one file through PendingFile.
/// @param path the file to create or replace.
/// @param fill callable taking a std::ofstream&.
/// @return false after printing an error, with an older file as it was.
template <class FillFn>
[[nodiscard]] bool replaceFile(const std::string& path, FillFn&& fill) {
  PendingFile file(path);
  return file.write(fill) && file.commit();
}

/// @brief Read a whole regular file. Prints nothing.
/// @param path the file.
/// @param[out] text its content; not complete when false is returned.
/// @return false when it is missing, empty, larger than 256 MiB, not a regular
/// file, or cannot be read to its end.
[[nodiscard]] inline bool readWholeFile(const std::string& path,
                                        std::string& text) {
  constexpr std::uintmax_t MAX_BYTES = 256u << 20;
  std::error_code ec;
  if (!fs::is_regular_file(path, ec) || fs::file_size(path, ec) > MAX_BYTES) {
    return false;
  }
  std::ifstream is(path, std::ios::binary);
  std::ostringstream os;
  // A read error part way shows on the stream written to, not on is.
  os << is.rdbuf();
  text = os.str();
  return os.good() && !text.empty();
}

}  // namespace basalt
