# Changelog

All notable changes to `basalt_ros2`. Format follows Added / Changed / Fixed, newest first.

This file tracks shipped changes. Planning and review detail lives in `dev/notes/`.

## 2026-12-29

### Added

- Calibration app, PREVIEW on Open recording: loads the recording and shows its pictures, without marks, and its accelerometer and gyro readings before any corner is detected and before the grid is confirmed. RUN ALL then uses the loaded recording, so it is read once, and writes the same files as without a preview.
- Calibration app: the mean rate in Hz beside each image and IMU topic on Open recording, and, for a bag with two or more cameras, how many frames have a picture from every camera, as a warning under 90 %.

### Changed

- Both calibration camera configs record left and right at 640x400 by default, the size `oak_ffc_3p_vio.yaml` runs at. Any other size works when the calibration config and the running config use the same one. They were 1280x800, and `visual_odometry_node` does not scale a calibration, so a new calibration gave it about twice the true focal length with no warning. Record again before using a 1280x800 calibration for odometry.
- README section 3 starts the odometry node with the calibration made in section 2.5, not one shipped with the package.
- `config/depthai-ros/oak_ffc_3p_rgb_stereo_calibration.yaml`: RGB is published raw on `/oak/rgb/image_raw`, still 3840x2160 at 4 fps and synced with the stereo pair. Since 2026-12-12 it was MJPEG only, which `basalt_calibrate` cannot read, so a bag recorded with it held no usable RGB images.
- README: a quick start for a GoPro or any one camera from photos, a table of which sections to follow for each camera, and the RGB and stereo recording marked optional. The install steps clone depthai-ros from Luxonis, branch `v3_jazzy`.
- Calibration app, camera tab: after a camera step that saves, the "First guess" marks are drawn again with the solved lens, as they already were when "Retry frames left out" added frames. Before, on a wide lens they stayed several pixels off the corners of a good result. Display only: the saved files and the pose cache are those of `--no-gui`.

### Fixed

- `CalibrationPublisherNode` took a calibration file without an image size to be 640x400. It now stops with an error, so no image size is built into the code.
- README section 2.1: the `runs/` row was outside its table.
- Test `test_radtan8_eight_terms_solved_in_two_stages_when_the_first_solve_stalls`, case `lower_cost`: its fake set stalled with one OpenCV version and converged on the first solve with another (5.0.0 and 4.6.0), because the two render slightly different images. The case now uses a set that gives the same outcome with both, and checks the exit code and the `run_all` bytes again.

## 2026-12-28

### Added

- Camera step, `pinhole-radtan8` with 8 terms, with `--no-gui` or `run_all`: when the first solve does not converge it is solved again from the same start with k3 to k6 held, then with them free. The second result is used when it ends on a lower cost over no fewer corners; otherwise the first one stays. `run_status.json` then records `radtan8_two_stage` as `kept` or `not_kept`, and a run whose first solve converges is unchanged, byte for byte. From a start with no distortion the solver cannot tell k1 from k4, k2 from k5 or k3 from k6, and on some sets it stalled at the damping limit: the EuRoC calibration bag ended at 2.78 px with exit 2 and now ends at 0.14 px with exit 0. A lens too wide for the model still does not converge.
- `basalt_calibrate_imu --opt-imu-scale`, off by default: the second solve of `optimize` also estimates the accelerometer and gyro scale and misalignment, as the `opt_imu_scale` tick box of upstream Basalt's window did. The solver always had the terms; no flag reached them. `run_status_imu.json` then holds `imu_scale_solved`. The app and `basalt_calibrate --with-imu` never solve them, and the flag is refused without `optimize` or `run_all` in `--gui-press`. With gravity free and scale fixed, an accelerometer scale error goes into gravity and the IMU position: on a synthetic rig a 2 percent error moved the IMU 1.5 mm and gravity to 10.005 m/s2.
- `basalt_calibrate --readmit-frames`, off by default, with `--no-gui` or `--gui-press run_all`, and as the "Retry frames left out" box under Options in the app: after the first solve the first-guess poses are computed again with the solved lens, frames that now qualify are added and the solve runs again. `run_status.json` then holds `frames_readmitted`, a count of timestamps. With nothing to add, every result file but that field is the same as without the flag. When frames are added, the held-out fit also starts from the solved-lens poses. A camera still needs 3 frames from the first guess. The first guess has no distortion, so a lens with distortion could lose a large share of its frames to the 15-corner first-pose test.
- Camera step: `run_status.json` gains `frames_usable`, the frames per camera with at least 15 corners that were not held out, beside `frames_used`. The app's results table shows the lowest share a camera solved on as a "Frames used" row. It is not a gate, it never warns, and no result changes. A frame enters the solve only when the first-guess pose explains 15 of its corners, so a poor first guess could drop most of a recording with exit 0 and no record of it.
- Camera-IMU step: a note in the log and the README that rolling shutter is not modelled.
- Camera step: a warning when the first guess for a `ds`, `kb4`, `eucm` or other curved-lens model falls back to a pinhole fit. Upstream Basalt warned here; the port had replaced the warning with a reassurance.
- Bag reader: prints the largest difference between the stamps of images grouped into one frame, warns above 1 ms, and warns with a count when an image was replaced by a later image of the same camera in the same frame. Images within 5 ms are still grouped as before, so no result changes; cameras that are not triggered together, and a camera faster than the grouping, are now reported.
- `run_status.json` and `run_status_imu.json` name the test that ended the solve: `stop_rule` is `increment`, `relative_cost`, `settled_answer`, or `none` when the iteration limit was reached, and `stop_lambda` is the damping of the last increment solved. A solve that stopped on `relative_cost` at a high `stop_lambda` may be stalled, not finished. No result changes.

### Fixed

- Camera step: the held-out error left out every held-out frame the first guess gave no pose, so a run that lost frames reported it over the frames that survived (0.53 px over 2104 corners on a `kb4` run where all 3991 give 0.97 px). Such a frame is now tried with the solved lens, which stays fixed in that fit. `run_status.json` gains `holdout_frames` and `holdout_frames_fitted`, and the app's "Held-out error" row notes when they differ. The saved calibration is unchanged.
- `--holdout-every` with more than one camera: the held-out pose fit now holds the transform between the cameras fixed, as it already held the intrinsics. It used to refit that transform to the held-out frames, so the held-out error read better than the saved rig deserved (on the two-camera test rig it read 2.9 px where the saved rig gives 4.1 px). The saved calibration does not change; only the held-out numbers do.

## 2026-12-27

### Added

- `config/calibration/aprilgrid_6x6_1920x1080.png`: the 6 x 6 AprilGrid as a 1920 x 1080 picture to show full screen on a monitor, as `scripts/generate_aprilgrid_image.py` draws it.
- `basalt_calibrate --no-gui --with-imu`: both steps in one command with no screen. After a camera step that converged it runs the camera-IMU step into the same result folder, with the camera time offset solved, and returns that step's exit code.
- `--imu-topic` on `basalt_calibrate` and `basalt_calibrate_imu`, and an IMU drop-down on the app's Open recording page when a bag holds more than one IMU topic. A bag from a robot with several IMUs can be calibrated against the one on the camera rig. A topic the bag does not have is refused with the list of its IMU topics; `run_status_imu.json` records the topic used. A bag whose IMU topics are all under `/fcu` now uses the first of them; before, it was read as having no IMU. `imu_topics` in `/api/inspect`, `imu_topic` in `/api/config` and `/api/state`.
- Calibration app, image view: zoom. Scroll over a picture to zoom about the pointer (up to x40), drag to move it, double click for the whole picture. Each camera zooms on its own and keeps its zoom from frame to frame; the caption gives the zoom. Marks stay at most 6 px on the screen, and past two screen pixels to one of the picture the pixels are drawn as squares. Pictures wider than 1600 px are sent scaled to 1600 px, so their zoom shows that scaled picture.

### Changed

- RAM check: a run on saved corners is no longer charged for corner detection, so the app does not refuse it (the full-size GoPro set with saved corners was estimated at 22.2 GB and ran under 8 GB). When the free RAM is short, detection runs on the threads that fit and says so; a run is refused or warned only when one thread does not fit, and 15 % of the free RAM, at least 1 GB, is kept unused. Detection takes the one-large-run lock itself when it needs it. `BASALT_CALIB_DETECT_THREADS` sets the most detection threads. The per-thread figure was measured again on the full-size GoPro set (5.2 GB on 2 threads, 10.3 GB on 4) and stays at 100 bytes a pixel.
- Calibration app, results: "Camera N to IMU" reads "x: -29.5 y: 4.0 z: 75.4 mm" with the target "Verify payload dimensions" and a yellow CHECK in place of "? MEASURE"; the camera table's distance from cam 0 names its axes the same way. Column headings are all capitals. The "Saved" line gives the result folder's path, so a copied table says where the result is.
- Calibration app, motion plots: the solved fit is a thin white line over the coloured dots of the readings. Drawn in the dots' colour the two ran together.
- Calibration app: named "ORCA Basalt Calibration" in the page heading, the browser tab and the desktop icon.
- Calibration app, Options: the camera + IMU tab's Options hold the four IMU noise values, which had a panel of their own. The greyed tick boxes, and the greyed "Robust limit" and "Stop below" boxes, are gone; none of them could be changed.
- Calibration app: "Single steps" lists its buttons one under another, numbered in the order to press them. Every View tick box is on when the page opens.
- README section 2 describes the finished calibration app: the two tabs by name, the pictures with their key and zoom, the plots, "Fit vignette", "Single steps" and the per-camera results. Lines about the removed Pangolin window and `--pangolin` are gone.

### Removed

- `libglew-dev` from `scripts/install_ubuntu_deps.sh` and `glew` from `scripts/install_mac_os_deps.sh`; nothing in this package uses OpenGL since the Pangolin window was removed.

### Fixed

- Calibration app, Open recording: for a bag with more than one IMU topic the page named the one with the most messages, while the reader used the first in the bag. Both now use the same rule.
- Calibration app, plots: the plot library's own legend ("Value -- cam 0 -- cam 1 --") ran out of the plot's box. Plots with more than one line name their colours in the line above the plot; a plot of one line has no legend.
- Calibration app: a picture wider than 1600 px is scaled to an exact size, not by a factor, so marks near its bottom edge sit on their corners.
- Calibration app: `/api/report` leaves out a report file over 32 MB, which it would have read a whole line at a time.
- Calibration app, image view key: the "first guess" mark had no entry in the key, and it was a small ring that differed from a used corner only by size and colour; it is now a filled dot with its own entry. The key drew "solved" larger than the picture does. The key now names only the marks whose View tick boxes are on.
- Calibration app, image view: marks were drawn half a pixel of the recording up and left of their corners, since a corner at (0, 0) is the middle of the first pixel. It is under one screen pixel on a whole picture and shows once zoomed in.

## 2026-12-26

### Added

- Calibration app, tab 1 results: a table with one line for each camera under the graded rows. Each line gives the camera's own mean error and the images it used, its lens (focal lengths, picture size, model) and, from the second camera on, how far it sits from cam 0 with the three parts of that distance and "? MEASURE". It serves one, two and three cameras, so a stereo + RGB result fits without scrolling through a row per value.
- `per_camera` (frames, corners and mean error of each camera, from `per_image_reprojection.csv`) and `calibration.from_cam0_mm` in `results.camera` of `/api/state`; `summarizeReport` in `calib_browse.h`.
- Calibration app: a "Single steps" panel in both tabs, closed until opened. Each button runs one button of that tab's calibrator, the same ones `--gui-press` takes: `load_dataset` first, then the others in any order the calibrator accepts. On tab 1 `optimize` is one iteration a press; on tab 2 it runs until it converges. The pictures and plots follow each press, and the panel says what the last press did. A press grades nothing: the step then reads as not run and the results table shows what is saved in the result folder. `save_calib` on tab 1 writes `calibration.json` without a status file, as it does from the command line, so the table is empty after it and RUN IMU STEP still needs a RUN ALL result. `run_all` and the motion capture buttons are not in the panel.
- `POST /api/run` with `{"step": "press:<camera or imu>:<button>"}`; `single` (the buttons of each tab), `progress.press` (step, button, and state: running, done, failed, not_converged) and `progress.press_error` in `/api/state`.
- `scripts/page_check_calib_app.py --single`: presses tab 1's buttons in order in Chrome and reads the panel.
- Calibration app, tab 1: the plot "Vignette" with the button "Fit vignette". The button fits how each camera's picture darkens towards its edge, on the camera step run in this session, and writes `vingette_<camera>.png` into the result folder of that camera step, as the `compute_vign` button of the old window did. The plot shows each camera's brightness against the distance from the optical centre, only where the fit had samples. It does not write `calibration.json`; the result table and the step states stay as they were.
- `POST /api/run` with `{"step": "vignette"}`, refused with 409 until this session holds a solved camera step, and after a change of the result folder. `progress.vignette_state` (none, running, done, failed), `progress.vignette_error`, `progress.what` (the job last started) and `view.vignette_id` in `/api/state`; `vignette` in `GET /api/plots?step=camera` after the job.
- `VignettePlot` in `calibration_helper.h` and `CamCalib::vignettePlot()`.
- Calibration app, tab 2: the plots "Accel", "Gyro", "Position" and "Rotation error", beside "Solver error". Accel and Gyro show the IMU readings as dots once the corners of the recording are found, and after a solve the readings the solved motion gives as lines. Position shows the IMU position worked out from the grid in camera 0 as dots and the solved motion as lines. Rotation error is the angle between the two orientations. A time without a value is a gap; the old Pangolin window drew 0 there. A recording longer than 4000 readings shows every Nth one, readings and solved values at the same times.
- `GET /api/plots?step=imu`: times, readings and solved values of those plots as JSON, behind the token. It answers 404 before the IMU step has read a recording, and for one without IMU readings.
- `MotionPlots` in `calibration_helper.h` and `CalibOverlay::motion`; `CalibApp::plots()`, which replaces `anglePlots()` and serves both steps.
- `scripts/page_check_calib_app.py --plots` also checks the four plots of tab 2 when the app holds a solved IMU step.
- Calibration app, tab 1: the plots "Error by angle" and "Error by direction". They show each camera's mean reprojection error against the angle between a corner and the optical axis, and against the direction around the axis (0 degrees is down in the picture, 90 degrees is right), in 2 degree bins. They count the corners of `mean_px` in `run_status.json`: frames without a pose, held-out frames and corners left out by `--reject-px` are not counted. A bin with fewer than 4 corners is not drawn, and the x axis shows only the part that has points. The plots are made from a step run in this app, so a result from an earlier session shows "No data yet" until the camera step is run again.
- `GET /api/plots?step=camera`: bin centres, mean error and corner count of both plots as JSON, behind the token.
- `AngleErrorBins` and `addAngleErrors` in `calibration_helper.h` and `CalibOverlay::angle_errors`.
- `scripts/page_check_calib_app.py --plots`: checks in Chrome that both plots are drawn for each camera with every point inside the axes.
- `scripts/page_check_calib_app.py --options`: checks in Chrome that the two option tick boxes turn their option on and off while the number stays in the field, and that "Lens model" in Options sets every camera's lens model.

### Changed

- Calibration app: the two tabs are named "Camera calibration" and "Camera + IMU calibration", without numbers, and each is drawn as an outlined tab with the open one filled. "1 Cameras" and "2 Camera + IMU" read like one camera against two. The page's own texts name the tabs the same way.
- Calibration app, tab 1 results: the rows "cam N lens" and "Baseline" are gone; the camera table holds both, the baseline as the cam 1 line.
- Calibration app: "Reset view" sits under the plot tabs, beside the plot's legend, so five plot tabs fit in one row.
- Calibration app, tab 1 Options: "Drop corners above, px" and "Hold out every Nth frame" each have a tick box. The box turns the option on and off, and the number stays in the field while the box is off, so it does not have to be typed again. Before, an empty field meant off. A box cannot be on without a number: ticked on an empty field, or left ticked when the field is emptied, it unticks itself and says the option needs a number.
- Calibration app, tab 1 Options: a "Lens model" list, the same choice as on Open recording, so the lens model can be changed and the step run again without leaving the tab. It sets one model for every camera of the run; when the cameras have different models, both lists say so in their tooltip.
- Calibration app: RUN ALL is refused with "Lens terms 4 needs the pinhole-radtan8 lens model" when 4 terms are chosen with another model, and the page says so beside the button. Before, the camera step loaded the recording and then failed.
- Calibration app: RUN waits for a setting typed in the sidebar just before the click, so the run uses it.
- `/api/config` and the `config` of `/api/state` have `reject_on` and `holdout_on` beside `reject_px` and `holdout_every`. A request that sends only the number still switches the option on when the number is above 0 and off when it is 0, and `--reject-px` and `--holdout-every` start the app with the box ticked. `reject_on` without a `reject_px` above 0, and `holdout_on` without a `holdout_every` of 2 or more, are refused. The calibration itself is unchanged: a run with the box off is a run without the option.

### Fixed

- Calibration app, tab 2: the "Starts from" line names the lens model of the camera result the step starts from. It showed the lens terms of the page's settings, so a pinhole result read "8-term lens".
- Camera calibration with `--holdout-every` and more than one camera: `train` in `run_status.json`, the training rows of `per_image_reprojection.csv` and the printed per-camera totals gave the error of a model the held-out fit had refitted, not of the calibration that was saved. The fit is one joint solve with fixed intrinsics, so it moved the camera-to-camera transform and every training pose (1.0 px reported for a 0.11 px result on a test set whose held-out pairs do not fit the rig). The training numbers now come from the saved result, and the app's image view and plots get the saved training poses back after the fit. `calibration.json` was never affected and runs without `--holdout-every` are unchanged. One-camera runs with `--holdout-every` that converge give the same files; one that does not converge (exit 2) can differ in the last printed digit of a training row. The `holdout` numbers are worked out as before.
- Calibration app: `/api/config` refuses a `reject_px` above 0 and below 1e-6, as `--reject-px` does. The smallest numbers a computer can hold scale to 0 on a small image, which stops the camera step at an assert.
- `scripts/page_check_calib_app.py --image-view` no longer times out on a recording without IMU data.

## 2026-12-25

### Added

- Calibration app, tab 1: an image view. Each camera's picture is shown with its detected corners, the corners the detector refused, the corners `--reject-px` left out, the first guess and the points where the solve puts the grid. A slider and two buttons step through the frames, and the View tick boxes turn each kind of mark on and off. Used, held-out, rejected, refused and no-pose marks differ by shape as well as colour. Pictures and corners show once detection ends; solved points show when the step ends.
- `GET /api/frame` (one picture as JPEG, at most 1600 px wide) and `GET /api/overlay` (the marks of one picture as JSON), both behind the token.
- `frameOverlayState`, `makeFrameOverlay`, `frameOverlayMeanPx` and the plain structs `FrameOverlay` and `CalibOverlay` in `calibration_helper.h`; `CamCalib::overlay()` and `CamCalib::setCornersReadyObserver()`.
- `scripts/page_check_calib_app.py --image-view`: checks the pictures, marks, frame controls and tick boxes in Chrome, and the time one frame takes.
- Calibration app, tab 2: the same image view on the camera + IMU step. The solved points are the grid projected with the solved motion at the image time plus the camera time offset, for the frames the solver was given. A frame left out of the solve (under 15 corners in any camera, within 100 ms of the ends of the IMU data, or moved off the spline by the camera time offset) is drawn with the no-pose mark and no solved points. Pictures and corners show once the corners are ready, solved points when the step ends saved or not converged; a failed or cancelled step shows none. The legend on tab 2 leaves out the held-out and rejected marks, which that step never makes.
- `CamImuCalib::overlay()`, `CamImuCalib::dataset()` and `CamImuCalib::setCornersReadyObserver()`.
- Calibration app, results table: a "Rejected corners" row when "Drop corners above" is on (corners left out, frames dropped, whether the set settled; FAIL when it did not) and a "Held-out error" row when "Hold out every Nth frame" is on (mean px; a caution when the held-out fit did not converge, not a gate, because that fit runs after the result is saved).
- `grade.missed` in `/api/state`: each limit a step did not meet, in words. `progress.has_imu` and `progress.imu_step_skipped` say whether the recording has IMU data and whether RUN ALL stopped before an IMU step it would have run.
- `scripts/page_check_calib_app.py --banner` and `--banner-without`: text the Cameras tab banner must and must not hold after a run.

### Changed

- `scripts/page_check_calib_app.py --image-view` checks each tab whose step has run, and times frames during the solve of each step.

### Fixed

- Calibration app: the "Saved, but a limit was missed" banner now names the limit (mean error, not converged, rejected corners did not settle). It read "RUN ALL stopped before the IMU step" for a recording with no IMU data, and every results row read PASS when the rejected set had not settled. The IMU step is mentioned only when the recording has IMU data.
- Calibration app: the stop reason of RUN ALL gives the missed limit in words, not the internal state name.

### Removed

- The Pangolin calibration windows and the `--pangolin` flag of `basalt_calibrate` and `basalt_calibrate_imu`. The browser app, `--gui-press` with `--gui-quit`, and `--no-gui` are the ways to run a calibration. The window's image overlay and its vignette, polar, azimuth, accel, gyro and position plots went with it.
- The vendored `thirdparty/Pangolin` and its build. Nothing links it, so the calibration tools no longer need OpenGL or GLEW.
- `include/basalt/utils/vis_utils.h`, which nothing included.
- `CamCalib::attachSolverOptions`, `CamImuCalib::attachSolverOptions`, `initGui`, `renderingLoop`, `setNumCameras`, `drawImageOverlay`, `CamImuCalib::computeProjections`, `recomputeDataLog` and `drawPlots`, and the `open_window` constructor argument of both calibrators.

## 2026-12-23

### Changed

- Both calibration solvers take their step and stop rules from `include/basalt/optimization/lm_step_rules.h` (`lmStepAccepted`, `lmIncrementConverged`). `SplineOptimization::stepAccepted` and `PosesOptimization::stepAccepted` are removed.
- Each `[ACCEPTED]` and `[REJECTED]` solver line ends with `undamped_inc`, the largest increment with the damping taken out, which is the value the stop test compares with `stop_thresh`.

### Fixed

- Camera solve: a step that raised the cost was taken when its predicted drop was also negative. It now uses the camera-IMU solve's rule, so a step is taken only if the cost does not rise.
- Both solves: a solve stuck above its minimum was reported converged and saved with exit 0. At the damping cap of 100 every increment is about 100 times smaller, and the raw largest increment fell under `stop_thresh`. The test now takes the damping out (`max_inc * (1 + lambda)`), so a stuck solve ends "not converged". A solve that ends on a rejected step at a true minimum, as the gate recording's does, still converges.
- Both solves: a step that took grid corners out of the cost could lower it and be taken. With the time offset free, a nearly undamped step moved the offset off the recording, the IMU terms alone cost less, and the next solve had no corners. A step that loses corners is now rolled back. No logged real run ever took such a step.
- Calibration window: the rejected-corner lookup in the image overlay goes through the tested `cornersOrEmpty` helper, which returns an empty set for a frame with no rejected corners.

## 2026-12-22

### Added

- Calibration app: SAVE in the sidebar of tab 2 after the camera-IMU step finished without converging. It saves that result with `converged: false` in `run_status_imu.json`, so the step reads "SAVED, MISSED A LIMIT". Its camera time offset is the starting value, because the second solve runs only after the first converges.
- Calibration app: Open recording shows the RAM the run needs and the free RAM, and lists the recordings in a folder beside the recent ones.
- Calibration app: the sidebar's Options set "Drop corners above", "Hold out every Nth frame" (`holdout_every`, 0 or 2 to 100000) and the lens terms; tab 2's sidebar sets the IMU noise.

### Changed

- Script test `test_imu_stage_stall_with_the_offset_free_is_not_saved` replaced by `test_imu_stage_solves_across_an_imu_gap`: its 0.3 s IMU gap no longer stalls. A stall taken for a settled answer stays covered by the self-test `settled_answer_rule`, and a failed solve that is not saved by the exit code 2 tests.
- Calibration app page laid out as the approved mockup: the cameras' image area on top, with the plot and results below; Open recording without tabs, with OPEN to go to them; numbered steps; View options. The image view itself is not built yet, so its slot, frame slider and View ticks are off.
- `scripts/page_check_calib_app.py --mockup PAGE --compare DIR` shows each view beside the mockup's at 1280x720 and checks the shared parts are in the mockup's order. Its overlap check counts only the part of a control shown inside its scrolling list.

### Fixed

- Camera-IMU solve: the 120 mm stereo + IMU recording (Part B) stalled at the damping cap and saved nothing. The last spline knots the data reach were held by one IMU sample, grew until one turned half a revolution, and the cost jumped. A weak prior on the rotation rate between neighbouring knots (`KNOT_RATE_PRIOR_STD`, 10 rad/s, in `spline_optimize.h`) holds them; both passes now converge and the camera time offset is solved. The 100 mm gate recording moves by 0.056 mm and 0.00005 px. The solver's reported cost now includes the prior; compare runs on reprojection error.
- Camera-IMU solve: a step that raised the cost was taken when its predicted drop was also negative, which gives a positive step quality; one raised the cost from 56 to 5e29 and moved the time offset out of the recording. A step is now taken only if the cost does not rise (`SplineOptimization::stepAccepted`).
- `scripts/page_check_calib_app.py --run camera` timed out on a recording without IMU data, where "Continue to the IMU step" is hidden.
- Calibration app: the sidebar read "0 camera(s)," when no recording was chosen; it now reads "No recording chosen", and RUN ALL is off until one is.
- Calibration app: SAVE is withdrawn when the recording, topics, grid, result folder, IMU noise or file format change after the stall, so it never saves an earlier step's result as this one's.
- Calibration app: a path typed into "Save to" must already exist; only the folder browser's New folder makes one.
- Calibration app: `radtan8_terms` and `holdout_every` must be whole numbers; a float was truncated.
- Calibration app: the RAM estimate reads only a recording the folder browser would offer, and an estimate of an earlier recording that ends late is dropped.

## 2026-12-21

### Added

- Calibration app: `basalt_calibrate` and `basalt_calibrate_imu` without `--no-gui` or `--gui-quit` serve a page in ORCA styling on 127.0.0.1, with a random token, `Host` and `Origin` checks, and open it in Chrome. Tab 1 runs the camera step, tab 2 the camera-IMU step, RUN ALL both; each runs on a worker thread with live progress, a solver plot, graded results and Cancel. A folder browser picks the recording, grid and result folder; recordings are described from their metadata, with compressed image topics greyed out. `--no-browser` prints the address only; `--pangolin` keeps the older window. The page, uPlot 1.6.30 and Chakra Petch (SIL OFL 1.1) are built into the program; cpp-httplib 0.20.1 is vendored in `thirdparty/cpp-httplib/`.
- `basalt_calibrate_imu`: `run_all` button and `--gui-press run_all`, the guide's steps in one press; it saves only a converged result and switches `opt_intr` off.
- `basalt_calibrate` takes `--accel-noise-std`, `--gyro-noise-std`, `--accel-bias-std` and `--gyro-bias-std` for the app's camera-IMU step.
- Both calibrators stop between images or solver steps when the app's Cancel is pressed, and then save nothing.
- `basalt_calibrate`, `basalt_calibrate_imu`: before a recording is read, each prints the RAM the run needs, estimated from the bag's message counts and image sizes, or a EuRoC folder's first frame. A run estimated above 2 GB, or one whose size cannot be estimated, takes a lock in `/run/user/<uid>/basalt_calib.lock` (or `/tmp/basalt_calib-<uid>.lock` when that folder is not the user's private one); a second such run in either program exits 1 and names the process holding it. The kernel drops the lock when a run ends or is killed. Small sets take no lock.
- A lock file that cannot be opened, is not a regular file of the user's with mode 0600 and one name, or was replaced while being locked refuses the run with its own message.
- When the estimate is above the free RAM (`MemAvailable`), a window refuses to load; `--no-gui` and `--gui-quit` runs print a warning and keep their exit code. The free RAM is checked before the lock is taken, and a refused load drops the lock.
- `BASALT_CALIB_LOCK_DIR` points the lock at a private folder, for tests; `scripts/conftest.py` sets it for every script test, so the tests run while a real calibration holds the real lock.

## 2026-12-19

### Changed

- ROS 2 bag reader (`basalt_calibrate`, `basalt_calibrate_imu`): each image is converted to 8-bit grey once, when the bag is read, and only that copy is kept; `mono16` keeps 16 bits. The images of a `bgr8` or `rgb8` recording take a third of the RAM they did: the camera-IMU step on `stereo_imu_air_02` (3980 images of 1280 x 800) peaks at 5.1 GB instead of 13.1 GB, and takes 3:00 instead of 4:30. The pixels the calibration sees are unchanged: corners and results are byte-identical on the gate recordings. An unsupported encoding or a short image is reported while the bag is read, with the same message as before.

## 2026-12-18

### Added

- `basalt_calibrate` and `basalt_calibrate_imu` keep every finished step in `runs/<yyyymmddhhmmss>_camera/` or `runs/<yyyymmddhhmmss>_imu/` in the result folder and never overwrite it. The files directly in the result folder are copies of the newest finished step, under the same names as before. `RunFolder` in `basalt/calibration/calibration_helper.h` does this for both programs.
- `basalt_calibrate_imu` writes `run_status_imu.json`: convergence, corners, mean error, gravity, camera time offset and the camera calibration it started from. A new camera result removes the copy in the result folder.
- `basalt_calibrate_imu --opt-intr` starts with `opt_intr` ticked, so `optimize` also changes the camera intrinsics. For tests; not advised.
- `package.xml`: `python3-numpy`, `python3-opencv`, `python3-scipy` and `python3-yaml`, which the scripts in `scripts/` need.

### Changed

- `README.md` sections 2.1, 2.4 and 2.5: the checked `--no-gui` and scripted commands come first, with how to judge each result, where results go and the RAM a recording needs. The stereo and IMU recording config is 20 fps, not 30.
- `basalt_calibrate_imu`: run again, `load_dataset` starts from the camera run the first camera-IMU step started from, not from its result, and refuses when that run was deleted. A `calibration.json` that was edited or copied into the result folder is still used, and `save_calib` keeps it as a camera run before it replaces it. One that is already a camera-IMU result, as in a result folder made before this change, is refused. `load_dataset` in the `basalt_calibrate` GUI does the same, so `save_calib` there puts the camera result back.
- `basalt_calibrate --no-gui`, `run_all` and the scripted `optimize` of `basalt_calibrate_imu`: a result folder or file that cannot be written is refused before the solve, not after it.
- `basalt_calibrate` and `basalt_calibrate_imu`: a result file that is a link into `runs/` is refused.
- `basalt_calibrate --no-gui` and `run_all`: a run that fails leaves every file of the earlier result, `run_status.json` included, which was removed before. A failure after the solve, such as a topic record or report that cannot be written, now also keeps the earlier `calibration.json`.
- `saveCalibFiles` writes into a folder only; the older `calibration.yaml` is moved aside by `RunFolder::finish`. `readWholeFile` in `basalt/utils/filesystem.h` reads a file and reports a read that stopped part way.
- `--gui-press` with `--gui-quit` opens no window in either program, so it runs with no display and needs no `PANGOLIN_WINDOW_URI=headless://`. The GUI script tests run with `DISPLAY`, `WAYLAND_DISPLAY` and `PANGOLIN_WINDOW_URI` removed.
- `basalt_calibrate` and `basalt_calibrate_imu` keep their solver options in `CamSolverOptions` and `CamImuSolverOptions` (`basalt/calibration/calibration_helper.h`). The window's sliders and tick boxes edit those fields; names, ranges and defaults are unchanged.
- `visual_odometry_node` and `calibration_publisher_node` read `calibration.yaml` with one shared reader, `calibFromYaml` in `basalt/calibration/calib_yaml_io.h`. Every Basalt camera model loads and an unknown one is refused. A pose quaternion up to 1e-3 from unit length, as a hand-typed 0.7071 is, is normalised with a warning; one further off or not finite is refused.

### Fixed

- `basalt_calibrate` GUI: `save_calib` after a new solve left the `run_status.json` and `per_image_reprojection.csv` of the earlier `run_all` in place, and `export_mono_intrinsics.py` accepted them for the new calibration. They are removed when the calibration differs.
- `basalt_calibrate_imu`: `opt_intr` is switched off, with a warning, when every camera of the camera result is pinhole-radtan8 with k3 to k6 at 0. The camera-IMU solve ignores the four-term lock, so a ticked `opt_intr` turned a four-term result into an eight-term one. With any other result `opt_intr` stays as set and a warning says it changes the intrinsics.
- `calibration.yaml` holds every field of `calibration.json` under the same keys, with the same values. It left out `rpmax` and the vignette, and wrote kb4, ds, eucm and ucm cameras as an unnamed `raw_params` list that neither node could read. Without `rpmax` the node computed its own valid image area, so a YAML could load a different camera than its JSON. The pose quaternion is now read as stored, as from JSON.
- `generate_stereo_camera_info.py` stopped with a `gemm` assertion under OpenCV 5: `stereoRectify` now gets the translation as a 3x1 column. It runs with OpenCV 4.6 and 5.0.
- `generate_calibration_files.py` and `generate_stereo_camera_info.py` read a value such as `1e-08` in `calibration.yaml` as a string: YAML 1.1 needs a decimal point. They now read it as a number.
- `generate_calibration_files.py` left `rpmax` out of the merged YAML, and gave the three-camera result the two vignette entries of the stereo file. It now keeps `rpmax` and takes each camera's own vignette entry, or none.
- `compare_calib.py` compared the translation on x and y only, the accelerometer and gyroscope bias on two of three axes, and the first file's time offset with itself, and gave percentages 10^4 times too small. It now compares every axis and both offsets, and reads `.json` or `.yaml`.
- `merge_calibrations.py` gave the three-camera result the two vignette entries of the stereo file. It now takes each camera's own entry, or none, as `generate_calibration_files.py` does.

### Removed

- `generate_stereo_camera_info.py` no longer reads `raw_params`; `calibration.yaml` names every parameter.

## 2026-12-17

### Added

- `basalt_calibrate_imu --opt-cam-time-offset` and `--no-opt-cam-time-offset`, on by default. The scripted `optimize` solves with the camera-IMU time offset fixed until converged, then again with it free, and writes `cam_time_offset_ns`.
- `SettledAnswer` in `basalt/calibration/calibration_helper.h`, the second stop rule of that free solve: over 10 accepted steps the cost falls by under 1e-5 of it, the offset moves under 0.001 ms and the camera positions under 0.01 mm. Steps that the solver rejects (`SplineOptimization::lastStepAccepted`) do not count, so a solve that stalls by rejecting them still exits 2.

### Changed

- `basalt_calibrate_imu`: a scripted `optimize` now changes `cam_time_offset_ns`. It kept the value in `calibration.json` before; `--no-opt-cam-time-offset` still does.
- `basalt_calibrate_imu`: `init_opt` leaves out frames less than 100 ms inside the time range of the IMU data, with or without the camera time offset, prints how many, and fails when none is left.
- `basalt_calibrate` GUI: `load_dataset` leaves out a `calibration.json` that `calibration_cam_topics.txt` records as made with other `--cam-topics`, with a warning. `calibTopicsMatch` in `basalt/calibration/calibration_helper.h` is the check, shared with `basalt_calibrate_imu`.

### Fixed

- `basalt_calibrate_imu`: with images that start before the IMU data and a negative time offset, `optimize` rejected every step and ended after 200 iterations with exit 2. The trajectory had knots there that no IMU sample held; it now covers the IMU time range only.
- `basalt_calibrate` GUI: `load_dataset` then `save_calib` without a solve saved the calibration of another topic and recorded it as this one, and `basalt_calibrate_imu` then accepted it. A calibration loaded without a record now stays without one until `init_cam_intr` starts a new one.
- `basalt_calibrate --no-gui` and `run_all`: when `calibration_cam_topics.txt` could not be replaced or removed, the new `calibration.json` was reported as the one of an earlier run and the old report stayed beside it. The run still exits 1.

## 2026-12-16

### Added

- `PendingFile` and `replaceFile` in `basalt/utils/filesystem.h` write a file beside its target and rename it when it is complete. A read-only target is refused and a symbolic link is followed.
- `saveCalibFiles`, `calibIsUsable`, `dropForeignCorners`, `dropForeignPoses`, `rotationFromRates` and `imuRateHz` in `basalt/calibration/calibration_helper.h`, shared by both calibration tools.
- ROS 2 bag reader: a warning when the bag lists more messages than could be read, or when a `.mcap` file does not end as one. A cut-off MCAP file gave a calibration from the part that was left, without a word.

### Changed

- `saveCalibToYAML` is replaced by `calibToYaml`, which returns the text. `saveCalib` of `PosesOptimization` and `SplineOptimization` is replaced by `saveCalibFiles`.
- `basalt_calibrate`: a corner or pose cache that cannot be read counts as no cache, so `--no-gui` and `run_all` detect again.
- `basalt_calibrate` GUI: `load_dataset` leaves out a cache of another dataset, `init_cam_intr` refuses an unknown camera model, and `init_opt` needs 3 usable frames per camera, as `run_all` does.
- `--reject-px`: the corner list of a dropped frame no longer counts as a change of the rejected set, which could cost refits and end in exit 2. Values above 0 and below 1e-6 are refused.
- The IMU rate comes from the whole recording when the first 101 samples disagree with it by more than a factor of 1.5, so one wrong timestamp no longer sets it. An IMU read in bursts of up to about 100 samples keeps its mean rate.
- `basalt_calibrate --no-gui` and `run_all` keep the `calibration.json`, `calibration.yaml` and report of an earlier run until the new calibration is ready. A run that fails leaves them; only `run_status.json` is removed at the start.
- A save without YAML renames an older `calibration.yaml` to `calibration.yaml.old`, and is refused when that file is read-only.
- `basalt_calibrate_imu`: `save_calib` needs an `optimize` that worked since the last `init_opt` or `init_cam_imu`. Before, the starting point could replace the camera result.
- `basalt_calibrate --cam-topics` records the list in `calibration_cam_topics.txt` beside `calibration.json`, and `load_dataset` in `basalt_calibrate_imu` refuses a calibration made with another list.
- `load_dataset` in `basalt_calibrate` clears the corners, poses and calibration of the load before it.
- ROS 2 bag reader: an image that does not fit its data is reported once, not on every read.

### Fixed

- `basalt_calibrate_imu` and the `basalt_calibrate` GUI: `save_calib` emptied `calibration.json` before writing it, so a full disk destroyed the camera result, and a YAML error left a new JSON beside an old YAML. Both files are now complete before either is replaced.
- `basalt_calibrate`: a save that ran out of disk space was reported as done, and `--no-gui --output-format yaml` ended with an abort when the YAML could not be written. Both now exit 1.
- Both tools: the pose cache could not be written to a full disk, or the AprilGrid file was missing, cut short or had no tags, and the program aborted. They now report it and exit 1.
- Both tools: pressing a button, or drawing, while corners were being detected read the corner map as it was being filled. Buttons that use the corners, and `opt_until_converge`, now wait, and the overlay says that detection is running.
- `basalt_calibrate`: a run refused for its dataset or its cache had already deleted the calibration of the run before.
- `basalt_calibrate`: images of two sizes in one camera were solved together, which could move the focal length with exit 0. Images that differ from the first full frame are left out, with an error.
- Both tools: a `calibration.json` for another image size was used as it was, with a focal length of the wrong scale.
- `basalt_calibrate` GUI: a `calibration.json` for another number of cameras was read and written past its end.
- `basalt_calibrate` GUI: `detect_corners` left the pose cache of another dataset beside the new stamp, where it passed as this dataset's.
- `basalt_calibrate` GUI: a refused second `load_dataset` left the old corners beside an empty dataset, and the next button crashed.
- `basalt_calibrate` GUI: `compute_vign` aborted, losing an unsaved solve, when the optical centre was far from the image centre, and did not report a PNG it could not write.
- Both GUIs: a frame slider dragged past its end read past the last timestamp.
- Both tools: a damaged length in a corner or pose cache could ask for tens of GB of memory.
- `basalt_calibrate_imu`: a gyro that reads zero gave a half turn between camera and IMU, and `init_cam_imu` reported success.
- `basalt_calibrate_imu`: with a camera time offset longer than the recording no corner was used, and the IMU readings alone converged and were saved.
- `basalt_calibrate_imu`: motion capture outside the IMU recording was paired with the first or last gyro reading, and its clock offset was read from an unsorted list, so one delayed message could set it.
- EuRoC reader: a timestamp that is negative or past the signed range, and a half-written line in `exposure.csv`, are now reported and skipped.
- `basalt_calibrate_imu`: a refused second `init_opt` had already replaced the measurements under the solver of the first. Everything that can fail is now checked first.
- `basalt_calibrate_imu`: a NaN IMU reading was accepted into the solve and could reach `calibration.json`. `init_cam_imu` and `init_opt` refuse such a recording, and the solver stops on a cost that is not finite.
- `basalt_calibrate_imu`: `init_cam_imu` and `init_mocap` aborted, or returned an arbitrary rotation, on a recording that rotates about fewer than three axes or has two equal timestamps.
- `basalt_calibrate_imu`: `init_mocap` before `init_opt`, or with motion capture stamps outside the recording, ended the program. `save_mocap_calib` before `init_mocap` saved identity poses, and a failed write was not reported.
- `basalt_calibrate_imu`: `load_dataset` refuses a `calibration.json` with values that are not finite, a focal length of 0 or a quaternion that is not a unit one, and drops cached corners and poses that do not fit the dataset.
- ROS 2 bag reader: an unsupported image encoding, a timestamp before 1970, a damaged SQLite bag or a motion capture pose with a zero quaternion ended the program. The first is reported and its frames are skipped, the next two refuse the bag, and the last is ignored with a warning.
- EuRoC reader: an image that cannot be decoded, or in an unsupported format, and a blank or half-written line in `data.csv` are now reported and skipped.
- `run_status.json` was not valid JSON when the dataset path held a quote or a backslash.

## 2026-12-15

### Added

- Tests: `basalt_calibrate_imu` refuses a bag whose image topics hold no message, and a `calibration.json` with fewer `T_imu_cam` entries than intrinsics. A self-test case drives the camera-IMU `optimize` with the increment test switched off and checks that the relative-cost stop ends the solve.
- Tests for the IMU stage: buttons that find no corner or no pose report failure to a script, `--cam-topics` with a EuRoC dataset is refused, an unconverged `optimize` stops the presses before `save_calib`, the default noise values reach the saved calibration, and spline knots start from the poses across more than two poses.
- `PosesOptimization::fixedIntrinsics()` returns the fixed-parameter mask, and a self-test checks it is dropped with the model it was set for and kept when a load fails.

### Changed

- `--cam-topics` refuses a topic name holding whitespace, which a ROS 2 topic name cannot, because the dataset stamp separates topics with spaces.

### Fixed

- ROS 2 bag reader: an image message whose data is shorter than its width, height and step claim was read past its end. Such a frame is now reported and skipped.
- ROS 2 bag reader: a numeric `frame_id` too long for `std::stol` threw and ended the program. The frame is now kept with its exposure unset.
- `basalt_calibrate`: when no frame had an image from every camera, for example a bag whose frames from one camera are all skipped, `init_cam_intr` read past the last frame and crashed. It now reports the problem, and the run exits 1.
- `basalt_calibrate_imu`: `init_opt` read 101 gyro samples and one gyro sample per accel sample without checking the lists, past the end for a bag with few IMU messages or none, and `init_cam_imu` and `init_mocap` read the sample before the first. The IMU rate now comes from the samples there are. All three are refused with fewer than two IMU samples, with sample 100 (or the last) no later than the first, or with unequal accel and gyro counts.
- `basalt_calibrate_imu` and the `basalt_calibrate` GUI: a truncated or empty `calibration.json` in the result folder ended the program at `load_dataset`. It is now reported; `basalt_calibrate_imu` refuses the load, and `basalt_calibrate` carries on as if there were no file.
- `basalt_calibrate_imu`: `save_calib` before `init_opt` saved the camera result back and reported success, a write that failed still printed "Saved", and a YAML file that could not be written ended the program. It is now refused before `init_opt`, and a failed write is reported with exit 1 from a script.
- `basalt_calibrate_imu`: one message stamped far from the rest made `init_opt` build a spline with more knots than an `int` holds. `init_opt` now refuses a span over 10^4 s and names a wrong timestamp as the likely cause.

## 2026-12-14

### Added

- Corner detection prints one warning when an image is longer than 4000 px on one side, and names the `stills_to_euroc.py --downscale` factor that brings it under. The tag detector may miss tags at that size: on 5568 x 4872 GoPro stills it left 17 of 152 frames without a pose and missed 26 percent of the corners on the rest.
- `scripts/generate_aprilgrid_image.py` renders a Kalibr-layout AprilGrid as a pixel-exact PNG for display on a monitor, reading the tag codes from the detector's own header. Checked by calibrating 40 synthetic views with `basalt_calibrate --no-gui`: 5652 of 5760 corners found, fx 450.31 against a true 450, mean reprojection 0.26 px.
- `--cam-topics <topics>` in `basalt_calibrate` and `basalt_calibrate_imu` chooses the image topics of a ROS 2 bag, and the order given sets the camera ids. One topic of a stereo bag gives a single-camera calibration. A topic that is not an image topic of the bag, a topic given twice, or the option with a dataset type other than a ROS 2 bag is refused: `basalt_calibrate` exits 1, and `basalt_calibrate_imu` fails at `load_dataset`.
- `basalt_calibrate_imu --gui-press <buttons>` presses GUI buttons in order at start and waits for each, and `--gui-quit` exits afterwards. An unknown button name exits 1 before anything runs, and the presses stop at the first that fails: exit 1 if a button failed, 2 if `optimize` did not converge in 200 iterations, else 0.
- `DatasetIoFactory::getDatasetIo` takes the topic list, `Rosbag2IO::selectCamTopics` applies it, and `CamCalib::setCamTopics` and `CamImuCalib::setCamTopics` pass it on.

### Changed

- `basalt_calibrate_imu` default IMU noise is now the BNO086 values, `--accel-noise-std 0.02` and `--gyro-noise-std 0.0005`, in place of the BMI160 values 0.016 and 0.000282.
- `README.md` gains the steps for a single camera, then a single camera plus IMU, from a ROS 2 bag.
- The dataset stamp gains a `cam_topics=` line when `--cam-topics` is given, so the corner cache of one topic is refused for another. Without the option the stamp is unchanged and older caches stay valid.

### Fixed

- `basalt_calibrate_imu`: `load_dataset` on a dataset that cannot be read or has no images, or without `calibration.json` in the result folder, crashed. It now prints an error and loads nothing; the dataset, caches and solver of an earlier load are dropped first.
- `basalt_calibrate_imu`: a second `load_dataset` replaced the calibration under a solver that still pointed at the old one, so `optimize` read freed memory. Each load now starts a new solver, and `optimize` needs `init_opt` again.
- `basalt_calibrate_imu`: the corner and pose caches carried no record of their dataset, so the caches of one camera topic or bag were solved with the calibration of another. `detect_corners` now writes `calib-cam-imu_dataset_stamp.txt`, and `load_dataset` uses a cache only with a matching stamp. A cache without a stamp, from an older version, is ignored; press `detect_corners` again. A truncated cache is reported and ignored.
- `basalt_calibrate_imu`: IMU noise and bias values of 0, below 0, NaN or inf were accepted and gave a calibration with the IMU terms switched off or infinite. They are refused with exit 1.
- ROS 2 bag reader: a bag that could not be opened still returned a dataset with an unset camera count. It now returns none.
- `basalt_calibrate_imu`: a bag with a camera count other than `calibration.json` was loaded and the solver read past the extrinsics. `load_dataset` now refuses it, and checks the number of extrinsics as well as intrinsics.
- `basalt_calibrate_imu`: the camera-IMU solve started every spline knot at the first camera pose. With one camera, or with the default IMU noise on a stereo bag, the first steps were rejected and the solve stalled near 100 px mean reprojection. The knots now start from the camera poses interpolated at each knot's time.
- `basalt_calibrate_imu`: `optimize` never reported convergence on real data, because the largest increment stayed above `stop_thresh` after the cost had stopped changing. It now also stops after two accepted steps in a row that each lower the cost by less than 1e-9 of it, the rule the camera stage uses.
- `basalt_calibrate_imu`: `detect_corners` pressed before a dataset was loaded crashed. It now prints an error, as the other buttons do.

## 2026-12-13

### Added

- `basalt_calibrate` GUI: a `run_all` button runs the whole calibration with the checks, options and output files of `--no-gui`, and leaves the result on screen. `--holdout-every`, `--radtan8-terms 4` and `--reject-px` are accepted without `--no-gui` and take effect in `run_all`. On the GoPro set the three files from `run_all` are byte-identical to the headless ones, with and without options.
- `basalt_calibrate --gui-press <buttons>` presses GUI buttons in order at start, and `--gui-quit` exits afterwards: 1 if a pressed button failed, else 2 if `run_all` saved but did not converge, else 0. With `PANGOLIN_WINDOW_URI=headless://` this runs the GUI code without a window.
- `basalt_calibrate --no-gui --reject-px P` rejects outlier corners after the solve and refits. Each pass scores every training corner against the current model, leaves out corners whose error is above `P * image height / 800` pixels, drops a frame that loses more than half its corners or keeps fewer than 15, and stops when the rejected set stops changing or after 6 passes. A rejected corner comes back if a later model fits it. A frame dropped for every camera at its timestamp is scored with the pose it had when it was dropped, so it returns only if the new intrinsics and extrinsics alone bring its corners under the threshold. Held-out frames are never rejected. A run whose rejected set is still changing after the last pass exits with code 2, like a solve that did not converge. With the option on, `per_image_reprojection.csv` gains `num_rejected` and `frame_dropped` columns and `run_status.json` gains a `reject` block; the default, 0, is off and gives byte-identical output to before. On the GoPro radtan8 set with `--holdout-every 5` (110 training frames, 2752 held-out corners) the effect is small and mixed: held-out median 0.654317 px without the option, 0.646809 at 1.0 and 0.640849 at 0.5, while held-out RMS rose from 1.284863 to 1.287637 and 1.289049. It is not recommended for that set; it is meant for data with real outliers.
- `PosesOptimization::clearAprilgridMeasurements` and `PosesOptimization::erasePose` let a caller replace the measurement set and refit from the current state.

### Changed

- `--holdout-every 1` is refused with "must be 0 or at least 2". The "needs --no-gui" refusals of `--holdout-every`, `--radtan8-terms 4` and `--reject-px` are removed.
- GUI: `optimize` and `opt_until_converge` are refused until `init_opt` has been pressed since the calibration was last loaded, reset or saved by `run_all`.

### Fixed

- GUI: pressing `init_opt` a second time added every corner to the solver again, so each was counted twice. `init_opt` now starts from an empty measurement set.
- GUI: `init_opt`, `compute_vign` or `save_calib` with yaml output, pressed before a calibration exists, crashed. They now print an error, and `save_calib` refuses a calibration that is not finite or a result folder it cannot write.
- GUI: `optimize` pressed without `init_opt`, or after `init_cam_intr` or `load_dataset` replaced the calibration, read unset or freed memory and could crash or exhaust memory. It is now refused with a message.
- GUI: `detect_corners` wrote the corner cache without `calib-cam_dataset_stamp.txt`, so a later `--no-gui` run in that folder was refused. It now writes the stamp.
- README: the GUI sequence for camera calibration left out `load_dataset` and `detect_corners`.
- A corner cache that could not be written ended `basalt_calibrate` with an uncaught exception from the detection thread, with and without `--no-gui`. The run now names the file it could not write, drops the corners and exits 1, and `detect_corners` reports the failure. The cache is written to a `.tmp` file and renamed, so a failed write leaves an older cache as it was.
- GUI: after a `run_all` that stopped on a corner cache cut short, the next drawn frame ended the program. A `run_all` that stops on an exception now drops its corners and initial poses; press `detect_corners` to detect again. The "run_all stopped" message names the result path.
- GUI: `detect_corners` reported success when it could not write the dataset stamp, and left its corner cache beside the stamp of an earlier dataset, whose next run then used those corners. It now removes that cache and reports the failure, also with `--no-gui`.
- GUI: `run_all` with `--holdout-every` now exits 1 and removes its result files when the saved `calibration.json` cannot be read back, instead of leaving the model fitted on the held-out frames on screen.

## 2026-12-12

### Added

- `basalt_calibrate --no-gui --radtan8-terms 4` estimates only k1, k2, p1, p2 of a `pinhole-radtan8` camera and holds k3 to k6 at exactly 0. The default, 8, is unchanged and gives byte-identical output to before. `PosesOptimization::setFixedIntrinsics` holds any chosen intrinsic parameters fixed in the camera-only solve; the camera-IMU solve does not use it yet.
- `basalt_calibrate --no-gui --holdout-every N` keeps every N-th frame out of the solve, fits the held-out poses afterwards with the calibration fixed, and reports their error separately. `per_image_reprojection.csv` gains a `holdout` column, and `run_status.json` gains `train` and `holdout` blocks (corners, mean, RMS, median, p90 in px). Tests: `test_holdout_frames_are_scored_but_not_solved`, `test_no_holdout_reports_zero_holdout_rows`, `test_holdout_every_one_refused`.

### Changed

- Two `basalt_calibrate --no-gui` runs on the same dataset now give a byte-identical `calibration.json`, on any core count. The pose-init RANSAC uses a fixed seed, up to 200 trials and a refit on its inliers; the solver sums in a fixed order. Results differ slightly from earlier versions: on the GoPro radtan8 set fx moved from 2669.68 to 2669.72 and one more frame gets a pose (135).
- The camera solver also stops when two accepted steps in a row each lower the cost by less than 1e-9 of the cost, and the `[CONVERGED]` log line names the test that fired.
- Pose initialisation logs how many poses kept their inlier refit, and held-out frames are fitted in timestamp order so `run_status.json` repeats too.

### Fixed

- A solver step with a NaN cost was accepted and could be saved. It is now rejected.
- A failed or non-finite pose-init RANSAC result could abort the program. The frame is now skipped.
- A corner cache holding frames, cameras or corner ids that the dataset or grid does not have terminated the program. Those entries are now dropped at load with a warning.
- Non-finite corner data aborted the camera solver. It now stops with an error and leaves the calibration unchanged.
- The camera-IMU stage used a failed pose initialisation as a real pose (identity). Those frames are now skipped. Not yet run on data.
- The held-out pose fit ran to the iteration cap on a non-finite cost. It now stops and reports the failure.

## 2026-12-11

### Added

- `basalt_calibrate --no-gui` runs every stage in order (detect, init, optimise to convergence or 200 iterations, save) and writes `per_image_reprojection.csv`. Exit 0 converged, 1 a stage failed, 2 not converged. Verified: `scripts/test_mono_euroc_calibrate.py` recovers a synthetic pinhole camera (fx 600) to within 0.5%.
- `scripts/stills_to_euroc.py` turns a folder of stills into a single-camera EuRoC dataset (8-bit grey, EXIF orientation ignored, synthetic timestamps, `manifest.csv`, optional integer `--downscale`). Tests: `scripts/test_stills_to_euroc.py`.
- `scripts/export_mono_intrinsics.py` writes `calibration.json`, `intrinsics.json` and a per-image error list at the source resolution. Tests: `scripts/test_export_mono_intrinsics.py`.

### Fixed

- The EuRoC reader always reported two cameras, so a single-camera dataset could not be calibrated. It now counts the `mav0/camN/data.csv` folders present. Regression test: `test_mono_euroc_calibrates_one_camera`.
- `CamCalib::computeProjections` dereferenced the GUI plotters when no GUI existed. Regression: the `--no-gui` calibration tests crash without the guard.
- `--no-gui` saved the initial guess with exit 0 when no frame was usable (an empty system reports converged). It now needs at least 3 usable frames per camera and every camera connected by a shared frame. Regression test: `test_no_usable_frame_exits_1`.
- Corners and poses cached in `--result-path` by another dataset were reused silently, because every stills dataset has the same synthetic timestamps. Caches now carry a dataset stamp and a mismatch exits 1; old outputs are removed at the start of a run. Regression tests: `test_stale_cache_from_another_dataset_refused`, `test_corner_cache_reused_with_its_stamp`.
- An unknown `--cam-types` name (including `fov`) silently became `eucm`. It now exits 1. Regression test: `test_unknown_camera_model_refused`.
- `per_image_reprojection.csv` gave errors for frames outside the solve against an identity pose; they are now `nan`, with a `num_projected` column the export weights by. Regression test: `test_frame_without_a_pose_is_reported_unused`.
- A one-image dataset read past the end of the frame list; `--no-gui` now needs 2 frames. A camera-count mismatch now fails at load in GUI mode too, instead of aborting in an assert. Regression tests: `test_single_frame_refused`, `test_gap_in_camera_numbering_counts_cam0_only`.
- `export_mono_intrinsics.py` now exports only a converged run made from `--dataset` (`run_status.json`), refuses non-finite intrinsics and an output folder that is an input. `stills_to_euroc.py` exits 1 on a missing input folder and removes a half-written dataset. Tests: `scripts/test_export_mono_intrinsics.py`, `scripts/test_stills_to_euroc.py`, and `test_downscaled_dataset_exports_source_intrinsics` end to end.

## 2026-11-10

### Added

- `scripts/generate_stereo_camera_info.py`, which turns a Basalt two-camera calibration into rectified `plumb_bob` camera_info YAMLs (Kalibr layout, with R and P including the stereo Tx term). Radtan8 intrinsics are refitted to plumb_bob and the fit error is printed, and `--output-size` rescales to a different deployed resolution. Verified on the OAK-FFC-3P stereo calibration: refit max error 0.13 px, 120 mm baseline recovered, output keys match `dev/ros_kalibr/down_camera_left.yaml`.
- `kb4` input support in `generate_stereo_camera_info.py` (Basalt kb4 is the OpenCV fisheye model), for rigs where `pinhole-radtan8` does not converge. Verified on a synthetic kb4 calibration with tan-series coefficients: refit max error 0.05 px (0.01 px with `--fit-k3`), with the injected k1 of 0.02 recovered as 0.019.

### Fixed

- `generate_stereo_camera_info.py` failed with `KeyError: 'fx'` on a Basalt `calibration.yaml`, because the YAML writer stores kb4 intrinsics as an unnamed `raw_params` list. Both layouts are now accepted. Regression test: `scripts/test_generate_stereo_camera_info.py` (YAML and JSON forms give identical output).

## 2026-09-27 (stage 2: reset path correctness)

### Added

- `OpticalFlowBase::setOutputQueue()`, `pushOutput()` and `hasOutputQueue()`, replacing the public `output_queue` raw pointer. The setter and the push share a mutex, so detaching the consumer returns only once any in-flight push has returned.
- `VisualOdometerNode::ResetCause`, an enum covering keypoint loss, odometry freeze, startup timeout, velocity bound, acceleration bound, non-finite state and solver failure, with `requestReset(cause)` as the single entry point. The cause is logged when the reset starts and again when it completes. Stage 5.3 needs it to tell "the world went away" from "the state went bad".
- `VisualOdometerNode::teardownEstimator()` and `drainOutputQueues()`, so the reset path and the shutdown path tear the estimator down the same way. Shutdown previously left the estimator alive and let the node destructor join a thread that could be blocked in a push.
- `dev/tools/stage2_reset_test.py`, 16 checks covering the stage 2 gate. It drives the node through 18 forced resets against the synthetic publisher, asserts every reset completed, and fails on any `Aborted` or assertion. Reverting the one-line B3 sentinel fix turns it red, so the case has teeth.

### Changed

- Optical-flow results are handed over with a non-blocking `try_push`. A blocking push under the detach lock would stall the optical-flow thread with the lock held and deadlock teardown. A full consumer queue means the estimator is behind, so the frame is dropped instead of buffered. The shutdown terminator retries for up to 100 ms rather than being dropped.
- `vio_health_max_acceleration` is now in m/s^2, not metres per second per frame. The shipped values were rescaled on the assumption of a 10 Hz stream, so the tuning is unchanged in practice: `vio_config.json` and `vio_config_lofi.yaml` go from `0.2` to `2.0`, `vio_config.yaml` from `1.0` to `10.0`, and the code default from `0.2` to `2.0`. README section 5.2 is updated.
- `last_odom_ns_` holds node-clock nanoseconds instead of the sensor stamp, and `vio_cycle_start_ns_` records when the current VIO cycle began.
- The teardown sequence is reordered: join `odometerThread` first, detach optical flow, take sole ownership of the estimator under `vio_mutex_`, drain its input queues, push the terminators, then drain its output queues until it reports finished. The join now happens outside `vio_mutex_`.

### Fixed

- The optical-flow thread no longer pushes into a destroyed queue. It tested `output_queue` and dereferenced it two lines later, while the queue belonged to a VIO estimator that is destroyed and rebuilt on every reset (finding B4). `patch_optical_flow.h` also dereferenced that pointer with no null check at all on shutdown.
- Teardown no longer deadlocks on a full output queue. `odometerThread` exits the moment `should_reset_` is set, so nothing popped `out_state_queue_`, and the estimator's processing thread blocked in a bounded push while the destructor waited to join it (finding D3). `VioEstimatorBase::drain_input_queues()` existed for this and had no caller.
- Teardown with IMU enabled no longer aborts the process. The IMU terminator was a default-constructed `ImuData`, whose `t_ns` of 0 and zero accel and gyro passed every `if (!data)` guard downstream and was integrated as a real measurement, so `IntegratedImuMeasurement::propagateState` asserted on a negative time delta. This fired on every teardown, including a clean shutdown. The terminator is now `nullptr`, the value no producer can emit (finding B3).
- Four null dereferences in `sqrt_keypoint_vio.cpp` `proc_func`. The `if (!data) break` guards inside the IMU catch-up loops left `data` null and the next statement dereferenced it, and the first pop was guarded by `BASALT_ASSERT_MSG`, which aborts in Release too. Every early exit now publishes the downstream terminators and sets `finished` (finding B3, R3).
- The odometry freeze watchdog compared a sensor stamp against `get_clock()->now()`, so any stream whose timestamps sit away from wall time reported an age of decades and forced a reset on every tick. A bag played without `--clock` tripped it continuously (finding M2).
- The watchdog returned early when no odometry had ever been produced, making "never produced a first fix" indistinguishable from healthy. Before the first fix the age is now measured from the start of the VIO cycle, and the reset is no longer gated on `startup_success_`, which had made the startup-timeout case unable to act on what it detected (finding M2).
- Acceleration health measured a velocity delta in m/s, not an acceleration, so the threshold silently meant something different at 6 Hz and at 20 Hz. It is divided by the real timestep between the two VIO states, taken from the sensor stamps (finding M5).
- The first state after a reset no longer false-trips the acceleration bound. `v_b_prev` started at zero, so the first sample reported the whole current speed as one step while the platform was simply already moving. The first sample now seeds the comparison instead of being checked (finding M5).

### Fixed, second pass after the review panel

Both panellists independently led with the same two findings, and both were right: the first version of this teardown replaced one deadlock with two others.

- `teardownEstimator()` called `VioEstimatorBase::drain_input_queues()` while the estimator's own thread was still consuming the same queues. That function was `while (!q.empty()) q.pop(d);`, and `pop()` on a `tbb::concurrent_bounded_queue` blocks, so losing the race for the last item parked the runtime thread for ever with no producer left to wake it. `drain_input_queues()` is now a bounded `try_pop` loop, and it is called only after the join, which is what its own comment always said it needed.
- The teardown drained the output queues for a bounded 2000 ms, warned "joining anyway", and then joined a thread that in that state is blocked in a push into the queue it had just stopped draining. Draining now runs on a helper thread for the whole of the join, so the estimator can always make progress and the join is guaranteed to return.
- The acceleration health check differenced two body-frame velocities. Those are expressed in different frames whenever the platform rotates, so 1 m/s through a 90 degree yaw over 0.1 s read as about 14 m/s^2 against a default bound of 2.0, and any brisk turn forced a reset. It differences the world-frame velocity now.
- `kStartupTimeout` was unreachable. `last_odom_ns_` is stamped on every publish including the pre-startup identity pose, so the first state made the watchdog believe a fix existed. A VIO that emitted states but never met the startup criteria published an identity pose to navigation for ever with no failsafe firing. Before startup succeeds the deadline now runs from the start of the VIO cycle.
- The watchdog read `get_clock()`, which returns zero until the first `/clock` message under `use_sim_time` and stops advancing when the clock is paused or stepped, while the timer driving it is a wall timer. Every watchdog deadline is now `steady_clock`, the base the health trackers already used.
- `requestReset()` published the cause after the flag with relaxed ordering, so `runtimeThread` could observe a pending reset whose cause was still the previous cycle's, and first-cause-wins let a keypoint-loss reset mask a non-finite-state reset raised microseconds later. The cause is now the synchronising variable, `ResetCause` is ordered by severity, and the worse cause wins.
- `~VisualOdometerNode` now pushes the null terminator into `optical_flow_->input_queue` after joining the camera thread (finding D4). Both panellists predicted that its absence hung Ctrl-C, and both were wrong about the consequence: measured on 2026-09-27, the process exits in 0.2 s with or without it, because D2, the `shared_ptr` cycle between the node and its device objects, leaks the node so that destructor never runs at all. D2 is masking D4. The line is inert today and is there for the moment stage 3.3a breaks the cycle, which is precisely why the plan says never to split 3.3a from 3.3b. `stage2_reset_test.py` asserts the destructor does not run, so it will say so the day that changes.
- `out_state_queue` and `out_vis_queue` were assigned after `initialize()`, which starts the estimator's processing thread. They are plain raw pointers that the thread reads unsynchronised, so this was a data race that could silently drop the first state of each cycle. They are wired before `initialize()` now.
- Optical-flow results dropped on a full consumer queue were invisible. `pushOutput()` counts them and `statusThread` warns, matching the `WARN_THROTTLE` the input side already had.
- An implausibly short timestep between two states turned ordinary velocity noise into an enormous acceleration. Timesteps below 5 ms are skipped with a throttled warning rather than silently, since silence would disable the bound on a stream with frozen stamps.
- `hasOutputQueue()` is removed. It had no callers and was exactly the test-then-push shape that B4 was about.
- Both test harnesses leaked node processes. `ros2 run` does not always exec the node in place, so killing the parent left a live node subscribed and publishing; `stage1_regression.py` was leaving four behind per run, and those orphans interfere with every later case and with anything else on the machine. Both suites now run each child in its own process group and escalate SIGTERM to SIGKILL on the group. They also write node output to a file rather than a pipe, because a pipe nobody drains fills at about 64 KB and blocks the node under test, which would look exactly like the hangs the stage 2 suite exists to detect.

## 2026-09-26 (stage 1: config and crash safety)

### Added

- `optical_flow_stereo_seed_disparity` in `VioConfig`, a double defaulting to `0.0`, read by both the YAML and the JSON loader. `0.0` is the pre-existing behaviour; stage 5.1 consumes it.
- Five node-level recovery keys with defaults that reproduce current behaviour: `vio_restart_min_features` (`0`), `vio_restart_feature_timeout` (`0.0`), `vio_publish_invalid_odometry` (`true`), `vio_stats_log_period` (`0.0`) and `init_imu_window_reset` (`-1.0`). Read and range-checked now, consumed as stages 3.2, 4.4, 5.2 and 5.3 land.
- `Recovery params: ...` startup log line, so the values the node actually picked up are visible without attaching a debugger.
- `dev/tools/loop_clock_publisher.py`, a synthetic stereo and IMU publisher whose clock wraps like a bag replayed with `--loop`. Used to verify the camera monotonicity guard and the `bgr8` conversion path without hardware.
- README rows for the six new keys, a calibration-publisher parameter subsection, and a statement that the seventeen `mapper_*` keys are inherited from upstream basalt and ignored here.

### Changed

- The node-level config reader is now table-driven. Each key is declared once with its name, target, default and valid range in `VisualOdometerNode::loadNodeConfig()`, replacing the duplicated YAML and JSON branches that had to be edited twice per key (finding M14). Out-of-range values are clamped with a warning instead of being accepted.
- A calibration file is now required and a bad one is fatal. `calib_path` empty, unparseable, or describing fewer than two cameras stops initialisation with a clear message rather than continuing on a stub calibration (finding B2). `RosCameraDevice::exportCalibration()` throws instead of returning a default-constructed `Calibration`.
- The `resize(2)` that trimmed extra cameras now only trims. A calibration with fewer than two cameras is rejected before that point rather than grown with default-constructed entries (finding D9).
- `vio_use_lm` and `vio_scale_jacobian` are initialised in the `VioConfig` constructor. Both are inherited from upstream basalt with every use site commented out, so they were indeterminate bools that nothing read.

### Fixed

- `optical_flow_skip_frames: 0` no longer kills the process. The value reaches an integer modulo in all three optical-flow implementations, so `0` raised SIGFPE on the first frame; it is clamped to 1 with a warning (finding B1). The README instruction that told users to set it to `0` is corrected.
- `optical_flow_detection_grid_size` is clamped to the range 1 to the image width. `0` divided by zero in the detector, and a value past the image width wrapped a `size_t` to `SIZE_MAX` and walked the cell loop off the buffer (finding B1).
- A `LinearizationType` typo in a config file no longer calls `std::abort()`. `load_minimal()` throws a `std::runtime_error`, which the node's existing catch turns into a warning and a fallback to defaults (finding M8).
- `publish_interval_hz: 0` no longer raises SIGFPE in the calibration publisher. The clamp moved from the quotient to the divisor (finding M9).
- Duplicate or out-of-order camera timestamps are dropped instead of aborting the estimator, mirroring the guard `ros_imu.cpp` already applied. A bag replayed with `--loop` survives the wrap (finding D6).
- The 16-bit input path no longer memcpys from freed message memory. `convert_scratch_gray16_ = cv_ptr->image` made a shallow alias of the shared message buffer, which could also be non-continuous, so a flat memcpy read row padding as pixels. It is now a `copyTo` (findings X1 and D8).

### Added, second pass

- `dev/tools/stage1_regression.py`, a regression suite covering all 17 stage 1 failure modes. It builds its own config and calibration fixtures, runs the node against each, and asserts on what the node logged, failing on any `Aborted` or assertion in the output. No camera needed: every check happens during initialisation. Run it before starting work on a later stage.

### Fixed, second pass after the review panel

- `optical_flow_detection_grid_size` is now genuinely bounded. The first clamp checked the calibrated width only, but `keypoints.cpp` wraps on height as well, and the multiscale tracker detects on pyramid levels, so the smallest image the detector sees is the calibrated resolution shrunk by `optical_flow_levels - 1`. `detectKeypoints()` now returns early when the grid does not fit the image it was given, which covers every caller and every level, and the config clamp bounds against the smallest level rather than the full frame (finding B1).
- `optical_flow_levels` is clamped to [1, 6]. It reaches `ManagedImagePyr::setFromImage` as a `size_t` level count, so a negative value became about 1.8e19 and the pyramid build loop never terminated.
- Three more `std::abort()` calls removed, on an unsupported `optical_flow_pattern` in `optical_flow.cpp`. Same defect class as M8: driven by a config value, uncatchable, fatal on the robot. They throw now.
- An unsupported `optical_flow_type` returned a null `OpticalFlowBase::Ptr` that the caller dereferenced one line later. The factory rejects it with a message naming the valid values.
- NaN passed through the node config range table unchanged, because `std::min` and `std::max` both propagate it. yaml-cpp decodes `.nan`, and a NaN health threshold makes every `OdometerHealthTrack` comparison false, silently disabling the failsafe. Non-finite values are now rejected before clamping.
- A `VioConfig::load()` throw left `vio_config_` as a hybrid of the user's file and stock defaults while the log claimed "using defaults". It loads into a local and commits on success.
- `odom_watchdog_timeout_ms` is clamped to [100, 60000]. Zero or negative made the age test true on every tick, turning the freeze watchdog into a permanent reset loop.
- Calibration resolutions are validated strictly positive. A zero entry divided by zero in the calibration publisher's rescale path and made every size-derived bound meaningless.
- `RosCameraDevice::stop()` clears the timestamp latch, mirroring `RosImuDevice::stop()`. A stop/start cycle previously left the camera latched while the IMU's latch was cleared, so a restarted lower clock was rejected on one path and accepted on the other.
- `loadOptionalJSONKeys` no longer swallows type errors. A well-formed file with a wrong-typed value reported nothing and silently reverted to the default.

### Changed, second pass

- The out-of-order camera warning moved outside `buffer_mutex_`, which `cameraProcessingThread` polls every millisecond. Both device logs now use `PRIu64` instead of `%lu`, which printed the wrong value on 32-bit armhf.
- `NodeConfigSource` deletes its rvalue constructors, so binding a temporary is a compile error rather than a silent dangle.
- `config/basalt_ros2/vio_config.json` spelled a node-level key `config.vio_node_debug`. The reader looks for `vio_node_debug`, so the shipped file had never set it.

### Notes

- Stage 1 regression suite reports `17 of 17 passed` against the final build. Verification is no longer a set of throwaway `/tmp` fixtures.
- Stage 1 gate met except that the `--loop` verification used `dev/tools/loop_clock_publisher.py` rather than a recorded stereo bag, since no stereo bag matching the shipped 640x400 calibration is on this machine.
- The monotonic guard drops frames rather than re-anchoring, so a backward clock step still stalls the camera path until it catches up. Generalised clock-reset handling is stage 3.4, finding M4.
- Finding B3 now has a reproducer. On teardown, `visual_odometer_node.cpp:948` pushes a default-constructed `ImuData` as a sentinel, whose `t_ns` is 0. The estimator consumes it as a real sample and `IntegratedImuMeasurement::propagateState` aborts on `data.t_ns > curr_state.t_ns` with `data.t_ns` equal to minus the start timestamp. Evidence in `dev/notes/stage-1-verification-2026-09-26.md`. Owned by stage 2.3.
- Deferred with reasons: validating received image dimensions against the calibration is D7 (stage 6.3); parsing the config file once instead of three times belongs with stage 4.2; range checks on `optical_flow_max_iterations`, `vio_max_states` and `vio_max_kfs` are bounded-memory concerns for stage 6; `convertImageMsg` is 87 lines and was already over the cap before this stage, extraction is stage 4.1.
- Finding M2 also reproduced. The odometry watchdog compares a message-time `last_odom_ns_` against the wall clock, so a stream whose timestamps sit far from wall time reports ages of order 90,000,000,000 ms and forces an immediate reset. Owned by stage 2.4.

## 2026-09-26 (planning)

### Added

- `dev/notes/panel-review-2026-09-10.md` became the single completion work plan for the library. It carries 7 stages, 127 checkboxes and 6 stage gates, each item with its own verification criterion.
- Stage-by-stage rebuild instructions, a progress protocol and a documentation contract requiring every new setting to ship with its README row in the same commit.
- README settings audit recorded in section 7 of the plan. Coverage at audit was 31 of 50 `VioConfig` members and 12 of 17 ROS parameters.
- Six recovery mechanisms from `devel/git_diff_basalt_ros2.md` merged into the plan as stages 2.3, 3.2, 4.4, 5.1, 5.2 and 5.3. All six were confirmed absent from this tree.
- `CHANGELOG.md`, this file.

### Changed

- The 2026-09-10 panel review was corrected after an independent verification pass. Nine claimed blockers were regraded to five. One finding was marked false, two were promoted from major, and two missed findings were added.

### Fixed

- No source code changed. Every finding below is documented and scheduled, not yet implemented.

### Notes

Three new problems were found while building the plan, all scheduled:

- Two separate config readers exist. `VioConfig::load()` handles basalt keys, while `visual_odometer_node.cpp:433-478` reads node-level keys and duplicates each one across a YAML and a JSON branch.
- `visual_odometer_node.cpp:249-250` defaults the image topics to `/oak/stereo/left/image` and `/oak/stereo/right/image`, which contradicts the working topics used everywhere else in the README and launch file.
- `README.md:597` instructs `optical_flow_skip_frames: 0`, which causes an integer modulo by zero and a SIGFPE on the first frame.

## 2026-09-10

### Added

- Five AprilGrid calibration-motion diagrams in `assets/`, covering arc east-west, arc north-south, translation east-west, translation north-south, and yaw spin in both directions.
- `devel/generate_calibration_motion_diagrams.py`, the generator script for those diagrams.

### Changed

- README section 2.3 rewritten with the calibration motion technique and the embedded diagrams. The board is now placed on the ground facing up, replacing the earlier wall-mount instructions.
