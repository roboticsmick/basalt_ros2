/**
 * @file calib_server.cpp
 * @brief The calibration app's web server: page, state, events, browsing.
 */
#include <basalt/calibration/calib_server.h>

#include <basalt/calibration/calib_app.h>
#include <basalt/calibration/calib_browse.h>
#include <basalt/calibration/calib_web_assets.h>
#include <basalt/calibration/calibration_helper.h>
#include <basalt/utils/filesystem.h>

#include <httplib.h>

#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <thread>

extern char **environ;

namespace basalt {

namespace {

/// Recent recordings kept in the settings file.
constexpr size_t MAX_RECENT = 10;
/// Request bodies are a few hundred bytes of settings.
constexpr size_t MAX_BODY_BYTES = 64 * 1024;

/// @brief 32 hex characters from the system's random source.
std::string makeToken() {
  std::random_device rd;
  std::ostringstream os;
  for (int i = 0; i < 4; ++i) {
    os << std::hex << std::setw(8) << std::setfill('0') << rd();
  }
  return os.str();
}

/// @brief Compare without stopping at the first different character.
bool sameToken(const std::string &a, const std::string &b) {
  if (a.size() != b.size()) return false;
  unsigned char diff = 0;
  for (size_t i = 0; i < a.size(); ++i) diff |= a[i] ^ b[i];
  return diff == 0;
}

/// @brief The user's runtime folder, as for the one-large-run lock.
std::string runtimeFolder() {
  return fs::path(largeRunLockPath()).parent_path().string();
}

/// @brief Instance file naming the running app's port, token and pid.
std::string instancePath() {
  // WHY: in a shared /tmp another user could plant this file and send a
  // second start to a page of theirs.
  return runtimeFolder() + "/basalt_calib-" + std::to_string(getuid()) + ".json";
}

/// @brief ~/.config/basalt_calib/settings.json, never in the source tree.
std::string settingsPath() {
  // Tests point this elsewhere, so they never change the user's recent list.
  const char *dir = std::getenv("BASALT_CALIB_CONFIG_DIR");
  if (dir != nullptr && *dir != '\0') return std::string(dir) + "/settings.json";
  const char *home = std::getenv("HOME");
  return std::string(home ? home : "/tmp") + "/.config/basalt_calib/settings.json";
}

nlohmann::json readSettings() {
  std::ifstream is(settingsPath());
  try {
    nlohmann::json j = nlohmann::json::parse(is);
    if (j.is_object()) return j;
  } catch (const std::exception &) {
  }
  return nlohmann::json::object();
}

std::string safeDump(const nlohmann::json &j);
bool writePrivateFile(const std::string &path, const std::string &text);

/// @brief Put a recording first in the recent list.
void rememberRecording(const std::string &path) {
  if (path.empty()) return;
  nlohmann::json s = readSettings();
  nlohmann::json recent = nlohmann::json::array({path});
  if (s.contains("recent") && s["recent"].is_array()) {
    for (const auto &p : s["recent"]) {
      if (p.is_string() && p != path && recent.size() < MAX_RECENT) {
        recent.push_back(p);
      }
    }
  }
  s["recent"] = recent;
  if (std::getenv("HOME") == nullptr && std::getenv("BASALT_CALIB_CONFIG_DIR") == nullptr) return;
  std::error_code ec;
  fs::create_directories(fs::path(settingsPath()).parent_path(), ec);
  (void)writePrivateFile(settingsPath(), safeDump(s) + "\n");
}

/// @brief Write a file readable by the user only, replacing a regular file.
bool writePrivateFile(const std::string &path, const std::string &text) {
  // Truncated only after the checks, so a refused file keeps its content.
  const int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_NOFOLLOW | O_CLOEXEC,
                      0600);
  if (fd < 0) return false;
  struct stat st {};
  const bool mine = fstat(fd, &st) == 0 && S_ISREG(st.st_mode) &&
                    st.st_uid == getuid() && st.st_nlink == 1 &&
                    fchmod(fd, 0600) == 0 && ftruncate(fd, 0) == 0;
  const bool ok = mine && write(fd, text.data(), text.size()) ==
                              static_cast<ssize_t>(text.size());
  close(fd);
  return ok;
}

/// @brief Start a program without a shell, its output discarded.
bool spawn(const std::vector<std::string> &args) {
  std::vector<char *> argv;
  for (const std::string &a : args) argv.push_back(const_cast<char *>(a.c_str()));
  argv.push_back(nullptr);
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_addopen(&actions, 1, "/dev/null", O_WRONLY, 0);
  posix_spawn_file_actions_addopen(&actions, 2, "/dev/null", O_WRONLY, 0);
  pid_t pid = 0;
  const int rc =
      posix_spawnp(&pid, argv[0], &actions, nullptr, argv.data(), environ);
  posix_spawn_file_actions_destroy(&actions);
  if (rc != 0) return false;
  // Reaped when it ends, so no zombie stays behind.
  std::thread([pid]() { waitpid(pid, nullptr, 0); }).detach();
  return true;
}

/// @brief Open the page: a Chrome app window, else the default browser.
void openBrowser(const std::string &url) {
  if (std::getenv("BASALT_CALIB_NO_BROWSER") != nullptr) return;
  if (spawn({"google-chrome", "--app=" + url})) return;
  if (!spawn({"xdg-open", url})) {
    std::cerr << "WARNING: no browser could be started; open the address "
                 "above by hand"
              << std::endl;
  }
}

/// @brief Host, Origin and token checks for one request.
class Guard {
 public:
  Guard(int port, std::string token) : token_(std::move(token)) {
    const std::string p = std::to_string(port);
    hosts_ = {"127.0.0.1:" + p, "localhost:" + p};
  }

  /// @return true when the request may go on.
  bool allows(const httplib::Request &req) const {
    const std::string host = req.get_header_value("Host");
    if (host != hosts_[0] && host != hosts_[1]) return false;
    if (req.has_header("Origin")) {
      const std::string origin = req.get_header_value("Origin");
      if (origin != "http://" + hosts_[0] && origin != "http://" + hosts_[1]) {
        return false;
      }
    }
    // Static files are the public page code; everything else needs the token.
    if (req.path.rfind("/static/", 0) == 0) return true;
    const std::string given = req.has_header("X-Calib-Token")
                                  ? req.get_header_value("X-Calib-Token")
                                  : req.get_param_value("t");
    return sameToken(given, token_);
  }

 private:
  std::string token_;
  std::array<std::string, 2> hosts_;
};

/// @brief JSON text that never throws.
// WHY: dump() throws on bytes that are not UTF-8 (a log line cut inside a
// character, a Latin-1 file name); in the event stream that ended the
// program in the middle of a calibration.
std::string safeDump(const nlohmann::json &j) {
  return j.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

void sendJson(httplib::Response &res, const nlohmann::json &j, int status = 200) {
  res.status = status;
  res.set_header("Cache-Control", "no-store");
  res.set_content(safeDump(j), "application/json");
}

void sendError(httplib::Response &res, const std::string &error, int status = 400) {
  sendJson(res, {{"ok", false}, {"error", error}}, status);
}

/// @brief Parse a POST body as a JSON object.
bool parseBody(const httplib::Request &req, nlohmann::json &body) {
  if (req.body.size() > MAX_BODY_BYTES) return false;
  try {
    body = nlohmann::json::parse(req.body);
  } catch (const std::exception &) {
    return false;
  }
  return body.is_object();
}

/// @brief The page and its files.
void addStaticRoutes(httplib::Server &svr) {
  svr.Get("/", [](const httplib::Request &, httplib::Response &res) {
    const WebAsset *page = findWebAsset("index.html");
    BASALT_ASSERT(page != nullptr);
    res.set_header("Cache-Control", "no-store");
    res.set_header("Referrer-Policy", "no-referrer");
    res.set_header("X-Content-Type-Options", "nosniff");
    res.set_header("Content-Security-Policy",
                   "default-src 'self'; style-src 'self' 'unsafe-inline'; "
                   "img-src 'self' data: blob:; connect-src 'self'; frame-ancestors 'none'");
    res.set_content(reinterpret_cast<const char *>(page->data), page->size,
                    page->type);
  });
  svr.Get(R"(/static/(.+))", [](const httplib::Request &req,
                                httplib::Response &res) {
    const WebAsset *asset = findWebAsset(req.matches[1]);
    if (asset == nullptr) {
      res.status = 404;
      return;
    }
    res.set_content(reinterpret_cast<const char *>(asset->data), asset->size,
                    asset->type);
  });
}

/// @brief State, settings and the run buttons.
void addSessionRoutes(httplib::Server &svr, CalibApp &app) {
  svr.Get("/api/state", [&app](const httplib::Request &, httplib::Response &res) {
    sendJson(res, app.state());
  });
  svr.Get("/api/ping", [](const httplib::Request &, httplib::Response &res) {
    sendJson(res, {{"ok", true}, {"pid", getpid()}});
  });
  svr.Post("/api/config", [&app](const httplib::Request &req,
                                 httplib::Response &res) {
    nlohmann::json body;
    std::string error;
    if (!parseBody(req, body)) return sendError(res, "the settings are not JSON");
    if (!app.updateConfig(body, error)) return sendError(res, error);
    sendJson(res, {{"ok", true}});
  });
  svr.Post("/api/run", [&app](const httplib::Request &req,
                              httplib::Response &res) {
    nlohmann::json body;
    std::string error;
    if (!parseBody(req, body) || !body.contains("step") ||
        !body["step"].is_string()) {
      return sendError(res, "say which step to run");
    }
    const CalibAppConfig c = app.config();
    // A preview writes nothing.
    if (body["step"] != "preview" && !resultFolderUsable(c.result_path, error)) {
      return sendError(res, error);
    }
    if (!app.start(body["step"], error)) return sendError(res, error, 409);
    rememberRecording(c.dataset_path);
    sendJson(res, {{"ok", true}});
  });
  svr.Post("/api/cancel", [&app](const httplib::Request &, httplib::Response &res) {
    app.cancel();
    sendJson(res, {{"ok", true}});
  });
}

/// @brief A whole number from a query, within [0, limit).
/// @return false when it is missing, not a number or out of range.
bool queryIndex(const httplib::Request &req, const char *name, size_t limit,
                size_t &value) {
  const std::string text = req.get_param_value(name);
  if (text.empty() || text.size() > 9 ||
      text.find_first_not_of("0123456789") != std::string::npos) {
    return false;
  }
  value = static_cast<size_t>(std::strtoul(text.c_str(), nullptr, 10));
  return value < limit;
}

/// @brief Pictures and marks for the image view, and the plots made from
/// the marks.
void addViewRoutes(httplib::Server &svr, CalibApp &app) {
  constexpr size_t MAX_FRAMES = 10000000;
  constexpr size_t MAX_CAMS = 16;
  svr.Get("/api/frame", [&app](const httplib::Request &req,
                               httplib::Response &res) {
    size_t frame = 0;
    size_t cam = 0;
    if (!queryIndex(req, "i", MAX_FRAMES, frame) ||
        !queryIndex(req, "cam", MAX_CAMS, cam)) {
      return sendError(res, "say which frame and camera");
    }
    std::string jpeg;
    int width = 0;
    int height = 0;
    if (!app.frameJpeg(frame, cam, jpeg, width, height)) {
      return sendError(res, "there is no such picture to show", 404);
    }
    res.set_header("Cache-Control", "no-store");
    res.set_header("X-Full-Width", std::to_string(width));
    res.set_header("X-Full-Height", std::to_string(height));
    res.set_content(jpeg, "image/jpeg");
  });
  svr.Get("/api/overlay", [&app](const httplib::Request &req,
                                 httplib::Response &res) {
    size_t frame = 0;
    size_t cam = 0;
    const std::string step = req.get_param_value("step");
    if ((step != "camera" && step != "imu") ||
        !queryIndex(req, "i", MAX_FRAMES, frame) ||
        !queryIndex(req, "cam", MAX_CAMS, cam)) {
      return sendError(res, "say which step, frame and camera");
    }
    const nlohmann::json marks = app.frameMarks(step, frame, cam);
    if (marks.is_null()) {
      return sendError(res, "there are no marks to show", 404);
    }
    sendJson(res, marks);
  });
  svr.Get("/api/plots", [&app](const httplib::Request &req,
                               httplib::Response &res) {
    const std::string step = req.get_param_value("step");
    if (step != "camera" && step != "imu") {
      return sendError(res, "say which step");
    }
    const nlohmann::json plots = app.plots(step);
    if (plots.is_null()) {
      return sendError(res, "there are no plots to show", 404);
    }
    sendJson(res, plots);
  });
}

/// @brief Folder browser, recording and grid inspection, result folder check.
void addBrowseRoutes(httplib::Server &svr, CalibApp &app) {
  svr.Get("/api/browse", [](const httplib::Request &req, httplib::Response &res) {
    std::string path = req.get_param_value("path");
    if (path.empty()) path = std::getenv("HOME") ? std::getenv("HOME") : "/";
    std::string error;
    const nlohmann::json list = listFolder(path, error);
    if (list.is_null()) return sendError(res, error);
    sendJson(res, list);
  });
  svr.Get("/api/inspect", [](const httplib::Request &req, httplib::Response &res) {
    std::string error;
    const nlohmann::json info = inspectRecording(req.get_param_value("path"), error);
    if (info.is_null()) return sendError(res, error);
    sendJson(res, info);
  });
  svr.Get("/api/grid", [](const httplib::Request &req, httplib::Response &res) {
    std::string error;
    const nlohmann::json info = readGridInfo(req.get_param_value("path"), error);
    if (info.is_null()) return sendError(res, error);
    sendJson(res, info);
  });
  svr.Post("/api/result_folder", [](const httplib::Request &req,
                                    httplib::Response &res) {
    nlohmann::json body;
    std::string error;
    if (!parseBody(req, body) || !body.value("path", nlohmann::json()).is_string()) {
      return sendError(res, "say which folder");
    }
    std::string path = body["path"];
    if (path.empty() || path[0] != '/' || path.find('\0') != std::string::npos) {
      return sendError(res, "give an absolute folder path");
    }
    if (path.back() != '/') path += '/';
    // WHY: a path typed into "Save to" made folders on every typo; only the
    // browser's New folder sends create.
    std::error_code ec;
    if (!body.value("create", true) && !std::filesystem::is_directory(path, ec)) {
      return sendError(res, "that folder does not exist; Browse can make a new one");
    }
    if (!resultFolderUsable(path, error)) return sendError(res, error);
    sendJson(res, {{"ok", true}, {"path", path}});
  });
  svr.Get("/api/report", [&app](const httplib::Request &, httplib::Response &res) {
    // Per-image errors of the newest camera run, for the plot.
    constexpr size_t MAX_ROWS = 200000;
    const std::string report = app.config().result_path + REPORT_FILE;
    std::error_code report_ec;
    if (!fs::is_regular_file(report, report_ec)) return sendJson(res, {{"cams", nlohmann::json::object()}});
    // WHY: getline holds a whole line in memory, and a file put under the
    // report's name may be one line of any length.
    constexpr std::uintmax_t MAX_BYTES = 32u * 1024u * 1024u;
    const std::uintmax_t bytes = fs::file_size(report, report_ec);
    if (report_ec || bytes > MAX_BYTES) return sendJson(res, {{"cams", nlohmann::json::object()}});
    std::ifstream is(report);
    std::string line;
    nlohmann::json cams = nlohmann::json::object();
    constexpr size_t MAX_CAMS = 16;
    constexpr size_t MAX_LINE = 1024;
    std::getline(is, line);  // header
    for (size_t n = 0; n < MAX_ROWS && std::getline(is, line); ++n) {
      if (line.size() > MAX_LINE) continue;
      std::vector<std::string> f;
      std::stringstream ss(line);
      std::string item;
      while (f.size() < 8 && std::getline(ss, item, ',')) f.push_back(item);
      if (f.size() < 8) continue;
      if (!cams.contains(f[1]) && cams.size() >= MAX_CAMS) continue;
      nlohmann::json &cam = cams[f[1]];
      if (cam.is_null()) cam = {{"mean_px", nlohmann::json::array()}, {"used", nlohmann::json::array()}};
      cam["mean_px"].push_back(std::strtod(f[5].c_str(), nullptr));
      cam["used"].push_back(f[4] == "1" && f[7] == "0");
    }
    sendJson(res, {{"cams", cams}});
  });
  svr.Get("/api/places", [&app](const httplib::Request &, httplib::Response &res) {
    const nlohmann::json s = readSettings();
    const CalibAppConfig c = app.config();
    nlohmann::json places = nlohmann::json::array();
    if (std::getenv("HOME")) places.push_back({{"name", "Home"}, {"path", std::getenv("HOME")}});
    if (!c.dataset_path.empty()) {
      places.push_back({{"name", "Recording"},
                        {"path", fs::path(c.dataset_path).parent_path().string()}});
    }
    if (!c.result_path.empty()) places.push_back({{"name", "Results"}, {"path", c.result_path}});
    places.push_back({{"name", "/media"}, {"path", "/media"}});
    sendJson(res, {{"places", places},
                   {"recent", s.value("recent", nlohmann::json::array())}});
  });
}

}  // namespace

bool showRunningApp(bool open_browser) {
  constexpr ssize_t MAX_INSTANCE_BYTES = 4096;
  const int fd = open(instancePath().c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
  if (fd < 0) return false;
  struct stat st {};
  std::string text(MAX_INSTANCE_BYTES, '\0');
  const bool mine = fstat(fd, &st) == 0 && S_ISREG(st.st_mode) &&
                    st.st_uid == getuid() && (st.st_mode & 077) == 0;
  const ssize_t got = mine ? read(fd, text.data(), text.size()) : -1;
  close(fd);
  if (got <= 0) return false;
  text.resize(static_cast<size_t>(got));
  int pid = 0;
  int port = 0;
  std::string token;
  try {
    const nlohmann::json inst = nlohmann::json::parse(text);
    pid = inst.at("pid").get<int>();
    port = inst.at("port").get<int>();
    token = inst.at("token").get<std::string>();
  } catch (const std::exception &) {
    return false;
  }
  // A file left by a killed app names a process that has gone.
  if (pid <= 0 || port <= 0 || kill(pid, 0) != 0) return false;
  httplib::Client client("127.0.0.1", port);
  client.set_connection_timeout(1);
  client.set_read_timeout(2);  // a hung app must not stall the second start
  const auto reply = client.Get("/api/ping", {{"X-Calib-Token", token}});
  if (!reply || reply->status != 200) return false;
  // WHY: a reused port could answer 200 for another program; the app names
  // its own pid.
  try {
    if (nlohmann::json::parse(reply->body).value("pid", -1) != pid) return false;
  } catch (const std::exception &) {
    return false;
  }
  const std::string url = "http://127.0.0.1:" + std::to_string(port) + "/?t=" + token;
  std::cout << "The calibration app is already running: " << url << std::endl;
  if (open_browser) openBrowser(url);
  return true;
}

int runCalibServer(CalibApp &app, const CalibServerOptions &options) {
  httplib::Server svr;
  std::atomic<int> clients{0};
  std::atomic<bool> had_client{false};
  std::atomic<bool> stopping{false};
  const int port = options.port > 0 ? (svr.bind_to_port("127.0.0.1", options.port) ? options.port : -1)
                                    : svr.bind_to_any_port("127.0.0.1");
  if (port <= 0) {
    std::cerr << "ERROR: the calibration app cannot listen on 127.0.0.1" << std::endl;
    return 1;
  }
  const std::string token = makeToken();
  const Guard guard(port, token);
  svr.set_payload_max_length(MAX_BODY_BYTES);
  svr.set_pre_routing_handler([&guard](const httplib::Request &req, httplib::Response &res) {
    if (guard.allows(req)) return httplib::Server::HandlerResponse::Unhandled;
    res.status = 403;
    res.set_content("forbidden", "text/plain");
    return httplib::Server::HandlerResponse::Handled;
  });
  addStaticRoutes(svr);
  addSessionRoutes(svr, app);
  addBrowseRoutes(svr, app);
  addViewRoutes(svr, app);
  svr.Get("/api/events", [&](const httplib::Request &, httplib::Response &res) {
    ++clients;
    had_client = true;
    res.set_header("Cache-Control", "no-store");
    auto last = std::make_shared<uint64_t>(0);
    auto log_last = std::make_shared<uint64_t>(0);
    res.set_chunked_content_provider(
        "text/event-stream",
        [&app, &stopping, last, log_last](size_t, httplib::DataSink &sink) {
          // Wait up to 5 s for news; an unchanged state still gets a beat,
          // so a dead connection is found.
          for (int i = 0; i < 50 && !stopping && app.version() == *last; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          }
          if (stopping) return false;
          // At most about seven messages a second while the solver prints.
          std::this_thread::sleep_for(std::chrono::milliseconds(150));
          // An exception here is outside the server's own catch and would
          // end the program.
          try {
            *last = app.version();
            nlohmann::json s = app.state();
            s["log"] = app.logSince(*log_last, *log_last);
            const std::string msg = "data: " + safeDump(s) + "\n\n";
            return sink.write(msg.data(), msg.size());
          } catch (const std::exception &) {
            return false;
          }
        },
        [&clients](bool) { --clients; });
  });
  svr.Post("/api/shutdown", [&](const httplib::Request &, httplib::Response &res) {
    if (app.running()) return sendError(res, "a run is in progress; cancel it first", 409);
    sendJson(res, {{"ok", true}});
    stopping = true;
  });

  const std::string url = "http://127.0.0.1:" + std::to_string(port) + "/?t=" + token;
  const nlohmann::json inst = {{"pid", getpid()}, {"port", port}, {"token", token}};
  if (!writePrivateFile(instancePath(), inst.dump())) {
    std::cerr << "WARNING: cannot write " << instancePath()
              << "; a second start will not find this app" << std::endl;
  }
  std::cout << "Calibration app: " << url << std::endl;
  std::cout << "Over SSH: ssh -L " << port << ":127.0.0.1:" << port
            << " <this machine>, then open the address above." << std::endl;

  std::thread watcher([&]() {
    int idle_s = 0;
    while (!stopping) {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      const bool idle = had_client && clients == 0 && !app.running();
      idle_s = idle ? idle_s + 1 : 0;
      if (idle_s >= options.idle_exit_s) {
        std::cout << "No page open and nothing running; the calibration app stops." << std::endl;
        stopping = true;
      }
    }
    svr.stop();
  });
  if (options.open_browser) openBrowser(url);
  svr.listen_after_bind();
  stopping = true;
  watcher.join();
  std::error_code ec;
  fs::remove(instancePath(), ec);
  return 0;
}

int runCalibAppFromCli(const CalibAppConfig &config, bool open_browser) {
  if (showRunningApp(open_browser)) return 0;
  CalibAppConfig c = config;
  if (!c.result_path.empty() && c.result_path.back() != '/') c.result_path += '/';
  CalibApp app(c);
  CalibServerOptions options;
  options.open_browser = open_browser;
  // Tests that open and close many pages keep the app longer.
  const char *idle = std::getenv("BASALT_CALIB_IDLE_EXIT_S");
  if (idle != nullptr && std::isdigit(static_cast<unsigned char>(*idle))) {
    options.idle_exit_s = std::max(1, std::atoi(idle));
  }
  return runCalibServer(app, options);
}

}  // namespace basalt
