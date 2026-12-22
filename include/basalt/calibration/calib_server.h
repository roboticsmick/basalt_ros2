/**
 * @file calib_server.h
 * @brief The local web server of the calibration app.
 */
#pragma once

#include <string>

namespace basalt {

class CalibApp;
struct CalibAppConfig;

/// @brief How the server starts.
struct CalibServerOptions {
  bool open_browser = true;  ///< open the page in Chrome or the default browser
  int port = 0;              ///< 0 picks a free port
  /// Seconds with no page open and nothing running before the server ends,
  /// counted only after a page has connected once.
  int idle_exit_s = 20;
};

/**
 * @brief Show the page of an app that is already running, if there is one.
 *
 * Reads the instance file (port, token, process id) in the user's runtime
 * folder and checks that the app answers.
 *
 * @param open_browser open its page.
 * @return true when one is running; its address was printed.
 */
bool showRunningApp(bool open_browser);

/**
 * @brief Serve the app on 127.0.0.1 until the page asks it to stop, or until
 * no page has been open for idle_exit_s with nothing running.
 *
 * Every request needs the Host 127.0.0.1:port or localhost:port; a request
 * with an Origin needs the same origin; the page and every /api/ request
 * need the random token of this start. The address with the token is printed
 * and written to the instance file, readable by the user only.
 *
 * @param app the session to serve.
 * @param options see CalibServerOptions.
 * @return 0 after a normal stop, 1 when the server could not start.
 */
int runCalibServer(CalibApp &app, const CalibServerOptions &options);

/// @brief What basalt_calibrate and basalt_calibrate_imu do without
/// --no-gui, --gui-quit or --pangolin: show the running app, or start one
/// with these settings and serve it.
/// @param config settings from the command line.
/// @param open_browser false for --no-browser.
/// @return the exit code.
int runCalibAppFromCli(const CalibAppConfig &config, bool open_browser);

}  // namespace basalt
