# basalt_ros2

ROS2 Jazzy VIO node and ROS2 MCAP camera and IMU calibration built on [Basalt](https://gitlab.com/VladyslavUsenko/basalt) by Vladyslav Usenko et al. and a basalt_ros ROS1 library by [Matthew Tavatgis](https://github.com/Matt-Tav/). The node itself is camera and IMU agnostic: it subscribes to `sensor_msgs/Image` pairs and a `sensor_msgs/Imu` topic, so any driver that publishes those message types can drive it. The ROS examples in this README use a Luxonis OAK-FFC-3P (IMX577 RGB camera, dual OAK-FFC-OV9282-M12 global shutter mono cameras, BNO086 IMU) because that is the only rig the node has been tested on. Section 3.1 covers porting to other hardware. The calibration app also calibrates a single camera from photos, such as a GoPro, see section 2.

![Foxglove Basalt ROS2](assets/Foxglove_Basalt_ROS2.png)

---

## 1. Installation

The steps below install the OAK-FFC-3P example stack: depthai-core, depthai-ros and basalt_ros2. If your camera driver is not DepthAI, skip 1.2's depthai-core and depthai-ros clones and install your own driver instead, then continue from 1.3 with `basalt_ros2` in your workspace.

### 1.1 Prerequisites

Every command below writes paths as `$DEV_HOME/ros2_ws/...`, so set `$DEV_HOME` in `~/.bashrc` to the directory your colcon workspace sits in:

```bash
export DEV_HOME="/path/to/your/dev/root"  # e.g. ~ or /media/user/nvme
```

`ros2_ws` is just the workspace name used here. If yours is called something else, substitute it in every command, or symlink it. Paths are written out in full rather than as `$(pwd)` on purpose: a `$(pwd)` path silently resolves against whatever directory you happen to be in, so running a command from `src/` instead of the workspace root produces a confusing `src/src/...` not-found error rather than an obvious one.

Install system dependencies:

```bash
sudo apt-get update && sudo apt-get -y install --no-install-recommends \
  software-properties-common git libusb-1.0-0-dev wget \
  python3-colcon-common-extensions zip unzip tar
```

Set USB rules for OAK cameras. Skip this if your camera is not a Luxonis device:

```bash
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | \
  sudo tee /etc/udev/rules.d/80-movidius.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 1.2 Clone Repositories

The ROS package names published by depthai-ros carry a `_v3` suffix on Humble and Jazzy, for example `depthai_ros_driver_v3`. From Kilted onwards v3 is the default and the names are unsuffixed. The suffix applies only to the built ROS package name, not to the source directory: the checkout below still lives at `src/depthai-ros/depthai_ros_driver/`, and any config path you write keeps that unsuffixed spelling even though the `ros2 launch` package name you invoke it with carries `_v3`. This is the most common cause of a "package not found" error when following older instructions.

```bash
cd $DEV_HOME/ros2_ws/src

# depthai-core - required by depthai-ros. Verified branch for this workspace: v3_jazzy.
git clone https://github.com/luxonis/depthai-core.git
cd depthai-core
git checkout v3_jazzy
git submodule update --init --recursive
cd ..

# depthai-ros - OAK camera driver.
git clone https://github.com/luxonis/depthai-ros.git
cd depthai-ros && git checkout v3_jazzy && cd ..

# basalt_ros2 - this package
git clone https://github.com/roboticsmick/basalt_ros2.git
```

For a distro other than Jazzy, depthai's own build guide maps branches as follows: Humble uses `v3-humble` for both `depthai-core` and `depthai-ros`; Jazzy uses `v3-jazzy` for both; Kilted uses `main` for `depthai-core` and `kilted` for `depthai-ros`. Both repositories also have a `v3_jazzy` branch, with an underscore, which is the one used here. This driver does not have the contrast, saturation, brightness and exposure compensation settings of the configs in `config/depthai-ros/`, and ignores them.

If your camera driver is not DepthAI, clone only `basalt_ros2` from this block, and your own driver's repository. To calibrate from photos, such as a GoPro's, `basalt_ros2` is all you need: skip step 1 of section 1.4.

### 1.3 Install ROS Dependencies

```bash
cd $DEV_HOME/ros2_ws
sudo rosdep init   # skip if already initialized
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

### 1.4 Build

> Always run `colcon build` from `ros2_ws/`, not `src/`.

`-DBASALT_INSTANTIATIONS_FLOAT=ON` is required for basalt_ros2. It enables float optical flow templates not compiled upstream, and the float VIO estimator (faster on ARM NEON).

Calibration tools (`basalt_calibrate`, `basalt_calibrate_imu`) are built by default. The calibration app needs no extra library: its page and cpp-httplib are built in.

**Step 1 - Build the camera driver and dependencies.** For the OAK-FFC-3P example, this is depthai-ros:

```bash
cd $DEV_HOME/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
MAKEFLAGS="-j1 -l1" colcon build --symlink-install --executor sequential
```

> `-j1 -l1 --executor sequential` keeps RAM usage safe on Raspberry Pi 5. Parallel builds can run out of memory with 16 GB.

**Step 2 - Build basalt_ros2** (after your camera driver is installed):

```bash
cd $DEV_HOME/ros2_ws
source /opt/ros/jazzy/setup.bash
MAKEFLAGS="-j1 -l1" colcon build \
  --symlink-install \
  --packages-select basalt_ros2 \
  --cmake-args -DBASALT_INSTANTIATIONS_FLOAT=ON
```

---

### 1.5 Source the Workspace

```bash
source $DEV_HOME/ros2_ws/install/setup.bash
# Add to ~/.bashrc for persistence:
echo "source $DEV_HOME/ros2_ws/install/setup.bash" >> ~/.bashrc
```

---

## 2. Calibration

Calibrate before running the VIO node, whichever camera and IMU you use. Results go to the folder you give as `--result-path`. This section's recording commands use the OAK-FFC-3P driver as the worked example. Substitute your own driver's launch command and topic names if you are on different hardware, then follow the rest of the section unchanged.

| Your camera | Follow |
| --- | --- |
| GoPro, or any one camera, from photos | "Quick start: GoPro" below. |
| Luxonis stereo + IMU | Sections 2.2 to 2.5. |
| Luxonis stereo + IMU + RGB | Sections 2.2 to 2.6, with the optional RGB recording. |
| Another stereo + IMU rig with a ROS 2 driver | Sections 2.2 to 2.5, with your own topics. |

#### Quick start: GoPro

Gives the lens parameters of one camera from photos of a board. No ROS driver or IMU is needed.

**1. Get a board.** Show `config/calibration/aprilgrid_6x6_1920x1080.png` full screen at 100 % on a 1920x1080 monitor, or print it and glue it to something flat and stiff. For another screen size, make your own picture:

```bash
cd $DEV_HOME/ros2_ws/src/basalt_ros2
python3 scripts/generate_aprilgrid_image.py --width 2560 --height 1440 --output ~/aprilgrid.png
```

Measure the side of one black tag, in metres, and write it as `tagSize` in an `aprilgrid.json`, as in section 2.2. `tagSpacing` stays 0.3.

**2. Take 50 to 150 photos.** Use the lens mode and picture size you will use later, because the result is only right for those. Linear is the mode this was tested in. Move the camera, not the board. Fill the frame in some photos, put the board in every corner and along every edge in others, and tilt the camera up to about 45 degrees each way. Keep the photos sharp.

For video, save frames of a video of the board as PNG files and use those as the photos.

**3. Convert the photos.** `--downscale 2` suits photos wider than 4000 px. Leave it out for smaller ones.

```bash
cd $DEV_HOME/ros2_ws/src/basalt_ros2
python3 scripts/stills_to_euroc.py --input ~/gopro_photos --output ~/gopro_dataset --downscale 2
```

**4. Calibrate.** This opens the app in your browser. Tick "This is the board I filmed" and press RUN ALL.

```bash
cd $DEV_HOME/ros2_ws/build/basalt_ros2
./basalt_calibrate --dataset-path ~/gopro_dataset --dataset-type euroc --aprilgrid $DEV_HOME/basalt_calibration/aprilgrid.json --result-path ~/gopro_result --cam-types pinhole-radtan8
```

The results table should say PASS on every graded row. It passes a mean error under 1 px.

**5. Export the lens parameters**, scaled back to the size of the photos:

```bash
cd $DEV_HOME/ros2_ws/src/basalt_ros2
python3 scripts/export_mono_intrinsics.py --result ~/gopro_result --dataset ~/gopro_dataset --output ~/gopro_export
```

`~/gopro_export/intrinsics.json` holds `fx`, `fy`, `cx`, `cy` and the distortion coefficients by name. For OpenCV, pass them in the order k1, k2, p1, p2, k3, k4, k5, k6. All the options are in section 2.4, "Single camera from still images".

### 2.1 Overview

```text
Recording: Stereo + IMU (20 fps, oak_ffc_3p_stereo_imu_calibration.yaml)
  ├── Step 1: basalt_calibrate      → <result-path>/calibration.json + .yaml, cameras only
  └── Step 2: basalt_calibrate_imu  → <result-path>/calibration.json + .yaml, cameras + IMU
```

Run step 1 and then step 2 with the same recording and the same `--result-path`. Use a new `--result-path` for each recording. `--output-format yaml` writes `calibration.yaml` beside `calibration.json`, with the same keys and values, plus comments. `visual_odometry_node` and `calibration_publisher_node` read either file. `basalt_calibrate_imu` reads only `calibration.json`, so an edit to the YAML does not reach the next step.

| In the result folder | Written by | What it holds |
| --- | --- | --- |
| `calibration.json`, `calibration.yaml` | Both steps | The newest result. |
| `run_status.json` | Step 1 | Exit code, frames used and usable, reprojection errors and the stop rule of the camera step. |
| `per_image_reprojection.csv` | Step 1 | Reprojection error of every image. |
| `run_status_imu.json` | Step 2 | Convergence and its stop rule, mean error, gravity, time offset, and the camera calibration it started from. |
| `runs/<yyyymmddhhmmss>_camera/`, `runs/<yyyymmddhhmmss>_imu/` | Both steps | One folder for each finished step, never overwritten. The files above are copies of the newest. |

`frames_usable` counts, per camera, the frames with at least 15 corners that were not held out. A frame is used only when the first-guess pose explains 15 of its corners, so `frames_used` can be lower; the app's results table shows the lowest share as "Frames used", which is not a gate. `--readmit-frames` (with `--no-gui` or `--gui-press run_all`, or the app's "Retry frames left out" box) tries the left-out frames again with the solved lens and solves a second time when any qualify; `frames_readmitted` counts the timestamps added.

`stop_rule` in both status files is `increment` (the step fell under the limit), `relative_cost` (the cost stopped falling), `settled_answer` (IMU step: offset and camera positions stopped moving) or `none` (iteration limit reached). `stop_lambda` is the damping of the last step solved; `relative_cost` at a `stop_lambda` near 100 can mean a stalled solve, not a finished one.

- Step 2 always starts from the camera result of step 1, also when you run it again.
- A folder in `runs/` that ends in `.tmp` was left by a program that was stopped. Delete it.
- Names in `runs/` sort in the order the steps finished. When two finish in one second, or the clock was set back, the later one takes the next free number.
- Both programs hold every image of the recording in memory, as 8-bit grey (`mono16` as 16-bit). The 12.2 GB `bgr8` recording `stereo_imu_air_02` (3980 images of 1280 x 800) needs 5.1 GB of free RAM. Run one at a time.
- Each program prints `RAM: this run needs about ... GB` before it reads the recording. A run above 2 GB, or one whose size cannot be estimated, refuses to start while another one is running, in either program; the lock is `/run/user/<uid>/basalt_calib.lock`. The estimate leaves corner detection out when the result folder holds saved corners, and counts only the detection threads that fit the free RAM, of which 15 %, at least 1 GB, is kept unused. The app refuses to load a recording that still needs more RAM than is free; `--no-gui` only warns. Detection that starts later, after saved corners turn out unusable or `detect_corners` is pressed again, chooses its threads the same way, takes the lock when it needs it, and warns when one thread does not fit.

#### The calibration app

`basalt_calibrate` without `--no-gui` or `--gui-quit`, and `basalt_calibrate_imu` without `--gui-quit`, open the calibration app in a Chrome window, or the default browser. With the arguments of the commands below, every field is already filled in. Tick "This is the board I filmed" on Open recording first: nothing runs until the board is confirmed.

- Open recording lists the bag's image topics with a tick box each, and its IMU topics in a drop-down when there is more than one. Tick only the cameras to calibrate and choose the IMU on their rig; the other sensors in the bag are not read. From the command line these are `--cam-topics` and `--imu-topic`.
- Beside each topic, Open recording shows its message count and mean rate over the recording.
- PREVIEW, on Open recording, loads the recording and shows it before any corner is detected: the pictures with no marks on the camera tab, and the accelerometer and gyro readings on the Accel and Gyro plots of the "Camera + IMU calibration" tab. It needs no confirmed grid and writes nothing. Step through the frames to check the recording is the right one and the pictures are sharp. It needs the same free RAM as a run, and RUN ALL then uses the loaded recording instead of reading it again.
- Once a ROS 2 bag with two or more cameras is loaded, the camera tab says how many frames have a picture from every camera. Images within 5 ms are one frame. Under 90 % the line is a warning: the cameras were probably not triggered together, and a frame then shows "no picture in this frame" for the camera that has none.
- The "Camera calibration" tab is step 1. The "Camera + IMU calibration" tab is step 2: the same steps as pressing `load_dataset detect_corners init_cam_poses init_cam_imu init_opt optimize save_calib`, including the second solve that estimates the camera time offset, with `opt_intr` off. It is off for a recording without IMU data.
- RUN ALL runs the camera step, then the IMU step when "Continue to the IMU step" is ticked and the camera result is within its limits. Each step saves the files in the table above. The IMU step reuses the recording and corners of the camera step, so the bag is read once. RUN IMU STEP on the second tab runs step 2 alone, from the camera result in the result folder.
- The results table grades each step: camera mean error under 1.0 px; camera-IMU mean error under 2 px, with a caution above 1 px; gravity within 0.15 m/s^2 of 9.81; converged.
- Under the graded rows, the camera results give one line for each camera: its own mean error and images used, its lens, and from the second camera on its distance from cam 0, to check against a ruler.
- The pictures show each camera's frame with its marks; the key beside the frame slider names them, and the View tick boxes switch each kind on and off. The "first guess" marks are the grid corners at each frame's first pose: before the solve with the starting lens, which has no distortion, and after a step that saves with the solved lens, so they then sit on the corners. Scroll over a picture to zoom, drag to move it, and double click for the whole picture. Pictures wider than 1600 px are shown scaled to 1600 px.
- The plots of the camera step: solver error, error per image, error by angle from the picture's centre and by direction around it, and the vignette. The plots of the IMU step: solver error, accelerometer, gyroscope and position, each fitted line over its measured points, and rotation error. The fitted lines should follow the measured points.
- "Fit vignette", on the Vignette plot of the camera tab, fits the brightness fall-off of each lens, writes `vingette_<n>.png` to the result folder and plots the curves. It needs the camera step solved in this session of the app, into the same result folder. It does not write `calibration.json`, but a later `save_calib` of "Single steps" writes the vignette into it.
- "Single steps" presses one button of the step at a time, with the names of `--gui-press` except `run_all`, `init_mocap` and `save_mocap_calib`. A `save_calib` that changes the calibration removes `run_status.json`, which RUN IMU STEP needs; RUN ALL or `--no-gui` writes it again.
- Cancel stops after the current image or solver step and saves nothing.
- When the IMU step finishes without converging, nothing is saved and SAVE appears. SAVE keeps that result, marked not converged in `run_status_imu.json`; check it before use. Its camera time offset is not solved: the second solve runs only after the first converges.
- Open recording shows the RAM the run needs and the free RAM. A run needing more than is free is refused before the recording is read.
- The app listens on 127.0.0.1 only, and every request needs the token in the address it prints. Over SSH, forward that port and open the address. `--no-browser` prints the address without opening a browser.
- Starting it again shows the app that is running. Closing the page does not stop a run; the app stops 20 s after the last page closes, when nothing is running.
- `basalt_calibrate_imu --gui-press run_all --gui-quit` runs step 2 without opening the app.

### 2.2 AprilGrid Config

Create the AprilGrid configuration file (measure your own grid):

```bash
mkdir -p $DEV_HOME/basalt_calibration
cat > $DEV_HOME/basalt_calibration/aprilgrid.json << 'EOF'
{
    "tagCols": 6,
    "tagRows": 6,
    "tagSize": 0.088,
    "tagSpacing": 0.3
}
EOF
```

`tagSpacing` is a ratio (gap / tagSize), not an absolute distance. 1% measurement error is about 1-2 px reprojection error.

### 2.3 Record Calibration Data

Lay the **AprilGrid flat on the ground** and **move the camera rig above it, facing straight down**, through the motion pattern below (60-90 seconds per recording). The stereo + IMU config below records at 640x400 and 20 fps, the size the odometry runs at in section 3. This is a default, not a limit: to use another size, set `i_width` and `i_height` for `left` and `right` in both the calibration config and the config you run with. The two must match, because the odometry node does not scale a calibration or check its image size.

#### Motion technique

Good convergence needs two things at once, not one or the other:

- **Viewpoint diversity** for the stereo step. Enough angles and depths that the optimizer can separate focal length, distortion, and stereo baseline from each other, instead of them trading off against one another.
- **IMU excitation** for the IMU-camera step. Real angular velocity and linear acceleration on every axis, so the optimizer can observe gyro/accel bias, scale, and the IMU-camera time offset. A slow smooth drift across the board is enough for the stereo step but not the IMU step.

Cover all of the following in a single continuous recording:

1. **Full field of view.** Sweep the board corner to corner across the frame, not just through the center. Corner rays anchor the distortion model. If the board never reaches the frame edges, the outer distortion coefficients are extrapolated, not observed, and it shows up as edge warp later during VIO.
2. **Close and far.** Repeat the motion both close (board fills most of the frame) and far (board is a small fraction of it). Without that depth range, focal length and stereo baseline scale trade off against each other and the fit can look fine on the calibration residuals while still being wrong.
3. **Arcs.** Tilt the rig through the two arcs below, keeping the board centered in view the whole time. This excites the IMU's angular rate on both horizontal axes and gives the tilted viewpoints that separate focal length from distortion.

   ![Arc motion, east to west](assets/1_arc_east_west.png)
   ![Arc motion, north to south](assets/2_arc_north_south.png)

4. **Translations.** Glide the rig in the two straight lines below, optical axis pointed straight down throughout. This excites the IMU's linear acceleration on the horizontal axes and gives clean parallel-plane views for the stereo baseline.

   ![Translation, east to west](assets/3_translate_east_west.png)
   ![Translation, north to south](assets/4_translate_north_south.png)

5. **Yaw spins.** Rotate the rig in place directly over the board, clockwise then anticlockwise. This excites the IMU's yaw gyro axis and the IMU-camera time offset, the pair most likely to go unobserved if the recording is only arcs and translations.

   ![Yaw spin, both directions](assets/5_yaw_rotation.png)

Keep the motion brisk and continuous rather than fast and jerky. Jerky motion adds motion blur and dropped AprilTag detections without adding any extra IMU information.

**Terminal 1 - Camera driver (OAK-FFC-3P example):**

```bash
cd $DEV_HOME/ros2_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch depthai_ros_driver_v3 driver.launch.py \
  params_file:=$DEV_HOME/ros2_ws/src/basalt_ros2/config/depthai-ros/oak_ffc_3p_stereo_imu_calibration.yaml \
  camera_model:=OAK-FFC-3P
```

**Terminal 2 - Record:**

```bash
mkdir -p $DEV_HOME/basalt_calibration
source /opt/ros/jazzy/setup.bash
ros2 bag record -o $DEV_HOME/basalt_calibration/stereo_imu_calibration_record_cb1_01 \
  /oak/left/image_raw \
  /oak/right/image_raw \
  /oak/imu/data
```

Stop the recording. If you do not use the RGB camera, go on to section 2.4.

#### Optional: RGB and stereo recording

A second recording gives the RGB camera its own lens parameters, for rectification, and its position relative to the stereo pair. Visual odometry does not need it.

This config syncs all three cameras: RGB raw at 3840x2160 and the stereo pair at 640x400, all published at the RGB rate, 3 to 4 fps. Hold the rig still for about a second at each pose, because the RGB camera is a rolling shutter. The recording takes about 5 GB a minute.

**Terminal 1 - Camera driver (OAK-FFC-3P example):**

```bash
cd $DEV_HOME/ros2_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch depthai_ros_driver_v3 driver.launch.py \
  params_file:=$DEV_HOME/ros2_ws/src/basalt_ros2/config/depthai-ros/oak_ffc_3p_rgb_stereo_calibration.yaml \
  camera_model:=OAK-FFC-3P
```

**Terminal 2 - Record:**

```bash
cd $DEV_HOME/basalt_calibration
source /opt/ros/jazzy/setup.bash
ros2 bag record -o $DEV_HOME/basalt_calibration/stereo_rgb_calibration_record_cb1_01 \
  /oak/left/image_raw \
  /oak/rgb/image_raw \
  /oak/right/image_raw
```

Check the bag before you put the board away. The three topics must have the same message count, 3 to 4 for each second:

```bash
ros2 bag info $DEV_HOME/basalt_calibration/stereo_rgb_calibration_record_cb1_01
```

For normal running, use `oak_ffc_3p_vio.yaml` (section 3), where RGB is not synced and runs at its own rate. Matching an RGB picture to a stereo pair in the field needs RGB synced as well, which slows the stereo pair to the RGB rate.

If you are recording from a non-OAK camera, replace the launch command with your own driver's and the topic names above with your own left, right and (if present) colour image topics. Everything from Step 1 onward is hardware-independent.

### 2.4 Step 1: Stereo Camera Calibration and RGB cameras

Calibration executables are built to `$DEV_HOME/ros2_ws/build/basalt_ros2/`. Run from there:

```bash
cd $DEV_HOME/ros2_ws/build/basalt_ros2
./basalt_calibrate --no-gui \
  --dataset-path  $DEV_HOME/basalt_calibration/stereo_imu_calibration_record_cb1_01/stereo_imu_calibration_record_cb1_01_0.mcap \
  --dataset-type  mcap \
  --aprilgrid     $DEV_HOME/basalt_calibration/aprilgrid.json \
  --result-path   $DEV_HOME/basalt_calibration/stereo_imu_calibration_results_cb1_01 \
  --cam-types     pinhole-radtan8 pinhole-radtan8 \
  --output-format yaml
echo "exit code $?"
```

To see the images and corners, leave out `--no-gui`, tick "This is the board I filmed" and press RUN ALL in the app. With "Continue to the IMU step" unticked it does the same and writes the same files; ticked, it goes on to step 2 and `calibration.json` then holds the camera-IMU result.

**Check the result** before step 2:

```bash
cat $DEV_HOME/basalt_calibration/stereo_imu_calibration_results_cb1_01/run_status.json
```

- Exit code 0: it converged. 1: a stage failed and nothing was saved. 2: saved, but it did not converge.
- `mean_px` is under 1.0, ideally under 0.5.
- `rms_px` far above `median_px` means a few images have large errors. Find them in `per_image_reprojection.csv`, or run again with `--reject-px 1`, which leaves those corners out. A second grid in view, for example on a laptop screen, causes this when no tag ID is seen twice in the image. When one is seen twice, the terminal prints `Wild Apriltag detected. Hide them!` and that image is left out, which does no harm.

For the optional RGB and stereo recording. The cameras are numbered by topic name: 0 left, 1 RGB, 2 right.

```bash
cd $DEV_HOME/ros2_ws/build/basalt_ros2
./basalt_calibrate --no-gui \
  --dataset-path  $DEV_HOME/basalt_calibration/stereo_rgb_calibration_record_cb1_01/stereo_rgb_calibration_record_cb1_01_0.mcap \
  --dataset-type  mcap \
  --aprilgrid     $DEV_HOME/basalt_calibration/aprilgrid.json \
  --result-path   $DEV_HOME/basalt_calibration/stereo_rgb_calibration_record_cb1_01_results \
  --cam-types     pinhole-radtan8 pinhole-radtan8 pinhole-radtan8 \
  --output-format yaml
echo "exit code $?"
```

#### Single camera from still images

Calibrates one camera from a folder of JPEG or PNG stills of the AprilGrid, for example a GoPro. No IMU step follows.

**1. Convert the stills to a single-camera EuRoC dataset.** Images are written as 8-bit grey in stored pixel order, with EXIF rotation ignored, and with synthetic timestamps. `manifest.csv` maps each timestamp back to its source file.

```bash
cd $DEV_HOME/ros2_ws/src/basalt_ros2
python3 scripts/stills_to_euroc.py --input <stills folder> --output <dataset folder>
```

**2. Calibrate without the app.** Use a fresh `--result-path` for each dataset and each camera model. A run refuses a folder whose cached corners or poses come from another dataset, and writes `run_status.json` with its exit code, dataset path and frames used per camera.

```bash
cd $DEV_HOME/ros2_ws/build/basalt_ros2
./basalt_calibrate --no-gui --dataset-path <dataset folder> --dataset-type euroc --aprilgrid $DEV_HOME/ros2_ws/src/basalt_ros2/config/calibration/aprilgrid.json --result-path <result folder> --cam-types pinhole-radtan8
```

To try another model on the same images, copy `calib-cam_detected_corners.cereal` and `calib-cam_dataset_stamp.txt` from the first result folder into a new one to skip corner detection.

**Or calibrate in the app.** Leave out `--no-gui`, tick "This is the board I filmed" and press RUN ALL. It runs the same stages with the same checks and options as `--no-gui`, and writes the same `calibration.json`, `per_image_reprojection.csv` and `run_status.json`. The bullets below name the buttons of "Single steps" and `--gui-press`; `run_all` is RUN ALL.

```bash
cd $DEV_HOME/ros2_ws/build/basalt_ros2
./basalt_calibrate --dataset-path <dataset folder> --dataset-type euroc --aprilgrid $DEV_HOME/ros2_ws/src/basalt_ros2/config/calibration/aprilgrid.json --result-path <result folder> --cam-types pinhole-radtan8
```

- The files of an earlier run, `run_status.json` included, stay until the new result is complete, so a run that fails (exit code 1) leaves them as they were. Check the exit code: `run_status.json` describes the last camera run that was saved, not the one that failed. A result folder or file that cannot be written is refused before the images are loaded.
- `run_all` sets `huber_thresh`, `stop_thresh` and `opt_intr` back to their defaults.
- A `--result-path` whose corner or pose cache has no `calib-cam_dataset_stamp.txt` is refused. `detect_corners` writes the stamp, so pressing `load_dataset` and `detect_corners` again clears the refusal.
- `optimize` is refused until `init_opt` has been pressed since the calibration was last loaded, reset or saved by `run_all`. So after `run_all` the app holds the calibration that is in the files. `save_calib` writes the calibration `run_all` saved.
- After a `run_all` that failed (exit code 1) there is no calibration to save or optimise.
- The other buttons run the plain solve: `init_opt` ignores `--holdout-every`, `--radtan8-terms 4` and `--reject-px`, and writes no report. It needs 3 usable frames per camera, as `run_all` does.
- `load_dataset` leaves out corners and poses cached by another dataset or without a stamp, and says so; press `detect_corners`. It also leaves out a `calibration.json` made for another number of cameras or another image size.
- All images of a camera must have one size. Images of another size are left out, with an error that gives their number. A corner cache made from such images before 2026-12-16 is not checked; detect again in a fresh `--result-path`.
- `save_calib` writes `calibration.json`, and `calibration.yaml` with `--output-format yaml`, in full before it replaces either. When the calibration differs from the one that was there, it removes `run_status.json` and `per_image_reprojection.csv`, which describe the older one. If a file is read-only or the disk is full, it reports the error and the earlier files stay.
- A save without `--output-format yaml` renames an older `calibration.yaml` to `calibration.yaml.old` (then `.old2`, and so on), so it cannot be taken for the new result. A read-only one refuses the save.
- A button that uses the corners waits while they are being detected.

**3. Export the intrinsics.** Exports only a converged run (exit 0) made from `--dataset`, into a folder other than the result or dataset folder. Writes `calibration.json` (Basalt format), `intrinsics.json` (fx, fy, cx, cy, model, coefficients, image size, mean and max reprojection error over the frames used) and `per_image_reprojection.csv` (source filename, worst first; frames not used in the solve have `used` 0 and no error).

```bash
cd $DEV_HOME/ros2_ws/src/basalt_ros2
python3 scripts/export_mono_intrinsics.py --result <result folder> --dataset <dataset folder> --output <export folder>
```

| Setting | Range | Default | What it does |
| --- | --- | --- | --- |
| `stills_to_euroc.py --downscale` | Integer that divides both image dimensions | 1 | Shrinks the images before detection. The export scales the intrinsics back to the source resolution. For images longer than 4000 px on one side, use the smallest factor that brings the long side to 4000 px or less, 2 for 5568 x 4872: the tag detector may miss tags above that size. |
| `basalt_calibrate --no-gui` | Flag | Off | Runs detect, init, optimise (up to 200 iterations per solve) and save, then writes `per_image_reprojection.csv` and `run_status.json`. Exit 0 converged, 1 a stage failed or a camera has fewer than 3 usable frames, 2 not converged or `--reject-px` did not settle. |
| `basalt_calibrate --with-imu` | Flag | Off | With `--no-gui`: after a camera step that converged (exit 0), runs the camera-IMU step into the same result folder, as `basalt_calibrate_imu --gui-press run_all --gui-quit` does. One command for both steps, with no screen. The camera-IMU step takes `--gyro-noise-std`, `--accel-noise-std`, `--gyro-bias-std`, `--accel-bias-std` and `--imu-topic`, and the same `--cam-topics`, `--skip-images` and `--output-format` as the camera step; `--cache-name` names the camera step's caches only. A recording without IMU data ends with exit 1 after the camera step is saved. Exit code of the camera step when it is not 0, and then the camera-IMU step is not run; else of the camera-IMU step: 0 saved, 1 a step failed, 2 not converged. Refused without `--no-gui`. |
| `basalt_calibrate --holdout-every` | 0, or an integer of 2 or more | 0 | With `--no-gui` or `run_all`, keeps every N-th frame out of the solve and reports its error separately, as the `holdout` block in `run_status.json` and the `holdout` column in the CSV. Compare camera models on this figure. `holdout_frames` counts the held-out frames with at least 15 corners on any camera and `holdout_frames_fitted` those behind the figure; a frame without a first-guess pose is tried again with the solved lens, and the app notes any that are still missing. |
| `basalt_calibrate --radtan8-terms` | 8 or 4 | 8 | With `--no-gui` or `run_all`, and `pinhole-radtan8` on every camera. 8 estimates k1, k2, p1, p2, k3, k4, k5, k6. 4 estimates k1, k2, p1, p2 and holds k3 to k6 at exactly 0, and `run_status.json` records `"radtan8_terms": 4`. Compare the two with `--holdout-every` before choosing 4. With 8, a first solve that does not converge is solved again from the same start with k3 to k6 held and then free; the second result is used when it ends on a lower cost over no fewer corners, and `run_status.json` records `"radtan8_two_stage"` as `kept` or `not_kept`. |
| `basalt_calibrate --reject-px` | 0, or a number from 1e-6 to 1000 | 0 | With `--no-gui` or `run_all`. After the solve, leaves out corners whose reprojection error is above this many pixels at 800 px image height (scaled by image height / 800), drops a frame that loses more than half its corners or keeps fewer than 15, and refits, for up to 6 passes or until the rejected set stops changing. Held-out frames are never rejected. Each refit can take up to 200 iterations. Exit 2 if the rejected set is still changing after the last pass. Adds `num_rejected` and `frame_dropped` columns to the CSV and a `reject` block to `run_status.json`; with the option on, the `train` block covers kept corners only. 0 is off. |
| `basalt_calibrate --readmit-frames` | Flag | Off | With `--no-gui` or `--gui-press run_all`; in the app it is the "Retry frames left out" box under Options. After the first solve, computes the first-guess poses again with the solved lens, adds the frames that now qualify and solves again. `run_status.json` then holds `frames_readmitted`. |
| `basalt_calibrate --gui-press` | Button names: `run_all`, `load_dataset`, `detect_corners`, `init_cam_intr`, `init_cam_poses`, `init_cam_extr`, `init_opt`, `optimize`, `save_calib`, `compute_vign` | None | Presses these buttons in order at start, for example `--gui-press run_all`. An unknown name exits 1 before anything runs. Each press waits for corner detection to end. Refused with `--no-gui`. |
| `basalt_calibrate --gui-quit` | Flag | Off | Exits after `--gui-press` instead of opening the app. The presses carry on after one fails. Exit 1 if a pressed button could not do its work, else 2 if `run_all` saved but did not converge, else 0. No window opens, so it runs with no display, which is how the tests run the buttons. |
| `basalt_calibrate --cam-topics` | Image topics of a ROS 2 bag | Every image topic, alphabetical | ROS 2 bags only, with or without `--no-gui`. Calibrates only these topics; the order given sets the camera ids, so `--cam-types` follows the same order. One topic of a stereo bag gives a single-camera calibration. A topic that is not an image topic of the bag, a topic given twice, a topic holding whitespace, or the option with another dataset type exits 1. The dataset stamp records the list, so a corner cache made for other topics is refused. |
| `basalt_calibrate_imu --cam-topics` | Image topics of a ROS 2 bag | Every image topic, alphabetical | Give the list the camera calibration in the result folder was made with. A bag whose camera count differs from `calibration.json` is refused at `load_dataset`. |
| `basalt_calibrate --imu-topic`, `basalt_calibrate_imu --imu-topic` | An IMU topic of a ROS 2 bag | The first `sensor_msgs/msg/Imu` topic of the bag that is not under `/fcu`, or the first when all are | ROS 2 bags only. The IMU the camera-IMU step uses, for a bag that holds more than one, for example a flight controller's and the camera rig's. A topic that is not an IMU topic of the bag, or the option with another dataset type, exits 1 and lists the bag's IMU topics. Without the option, a bag with more than one IMU topic prints a note that names them. `run_status_imu.json` records the topic used as `imu_topic`. |
| `basalt_calibrate_imu --gui-press` | Button names: `load_dataset`, `detect_corners`, `init_cam_poses`, `init_cam_imu`, `init_opt`, `optimize`, `init_mocap`, `save_calib`, `save_mocap_calib`, `run_all` | None | Presses these buttons in order at start and waits for each. An unknown name exits 1 before anything runs. Every button except `load_dataset` is refused until a dataset is loaded. `optimize` repeats until the solver converges, at most 200 iterations, with the default options (except `opt_intr` with `--opt-intr`), then again with the camera-IMU time offset free unless `--no-opt-cam-time-offset` is given. `save_calib` and `init_mocap` are refused until `init_opt` has run, and `save_mocap_calib` until `init_mocap` has. |
| `basalt_calibrate_imu --gui-quit` | Flag | Off | Exits after `--gui-press` instead of opening the app. The presses stop at the first that fails, so `save_calib` never follows a failed step. Exit 1 if a button could not do its work, 2 if `optimize` did not converge, else 0. No window opens, so it runs with no display. |
| `basalt_calibrate_imu --opt-intr` | Flag | Off | With `--gui-press` only: `optimize` also changes the camera intrinsics. Not advised: it estimates the lens again from this recording and can put the IMU centimetres from its true position while the reprojection error still looks good. The app never does this. Switched off again, with a warning, when the camera result has four distortion terms. |
| `basalt_calibrate_imu --opt-cam-time-offset`, `--no-opt-cam-time-offset` | Flag | On | The `optimize` of `--gui-press` also estimates the camera-IMU time offset: it solves with the offset fixed until converged, then again with it free, at most 200 iterations each. The second solve also ends when, over 10 accepted steps, the cost falls by under 1e-5 of it, the offset moves under 0.001 ms and the camera positions under 0.01 mm. Writes `cam_time_offset_ns`, one value for all cameras. `--no-opt-cam-time-offset` keeps the value in `calibration.json`. The app always runs the second solve. `--opt-cam-time-offset` without `optimize` or `run_all` in `--gui-press` exits 1. |
| `basalt_calibrate_imu --opt-imu-scale` | Flag | Off | With `--gui-press`: the second solve of `optimize` also estimates the accelerometer and gyro scale and misalignment. For an IMU that is not calibrated at the factory, or when the solved gravity is far from 9.81 m/s2. The terms are saved in `calib_accel_bias` and `calib_gyro_bias` and the VIO uses them. The app and `basalt_calibrate --with-imu` never solve them. |
| `--cam-types` | `pinhole`, `pinhole-radtan8`, `kb4`, `ds`, `eucm`, `ucm` | Required | One model per camera. For in-camera dewarped images (GoPro Linear) use `pinhole-radtan8` or `pinhole`; `kb4` starts as a fisheye and drops most frames. |

- Images longer than 4000 px on one side may lose tags in detection with no error. On 5568 x 4872 GoPro stills, 17 of 152 frames got no pose and a quarter of the corners were missed; at `--downscale 2` every frame was used, and on the frames where both sizes found all 144 corners the error was the same. `basalt_calibrate` and `basalt_calibrate_imu` print one warning when detection meets such an image, on any camera and frame. It is not printed when a corner cache is loaded, and it goes to the terminal and the app's log. The 4000 px limit sits between the two sizes measured and is an estimate.
- Corner detection takes about 95 bytes of RAM for each pixel of a photo on each thread: 27 MP GoPro photos peaked at 5.2 GB on 2 threads and 10.3 GB on 4, and at `--downscale 2` at 2.7 GB on 4 threads. Detection uses half the cores, and fewer when the free RAM is short, and says so. `BASALT_CALIB_DETECT_THREADS=<n>` sets the most threads it may use, from 1 to the number of cores.
- `--no-gui` also works for the stereo and multi-camera runs above.

#### Single camera, then single camera plus IMU, from a ROS 2 bag

Calibrates one camera and its IMU from a bag recorded as in section 2.3. The bag may hold more cameras; `--cam-topics` picks the one to use. Run both steps with the same bag, the same `--cam-topics` and the same `--result-path`.

**1. Calibrate the camera.** Writes `calibration.json`, `per_image_reprojection.csv` and `run_status.json`. Exit 0 means converged.

```bash
cd $DEV_HOME/ros2_ws/build/basalt_ros2
./basalt_calibrate --no-gui --dataset-path <bag folder> --dataset-type bag2 --aprilgrid <aprilgrid.json> --result-path <result folder> --cam-types pinhole-radtan8 --cam-topics <image topic>
```

To use the app, leave out `--no-gui`, tick "This is the board I filmed", untick "Continue to the IMU step" and press RUN ALL.

**2. Calibrate the camera to the IMU.** Reads the camera calibration from the result folder and writes `calibration.json` with the camera-to-IMU transform added, and `run_status_imu.json`.

```bash
cd $DEV_HOME/ros2_ws/build/basalt_ros2
./basalt_calibrate_imu --dataset-path <bag folder> --dataset-type bag2 --aprilgrid <aprilgrid.json> --result-path <result folder> --cam-topics <image topic> --gui-press load_dataset detect_corners init_cam_poses init_cam_imu init_opt optimize save_calib --gui-quit
```

- To use the app instead, follow section 2.5 and add `--cam-topics`.
- Set the IMU noise flags for your IMU, from the table in section 2.5. Without them the BNO086 values are used.
- Datasheet accuracy figures, such as 0.3 m/s^2 or 3.1 deg/s, are not noise densities. Used as noise they leave the camera-to-IMU translation at zero while the reprojection error still looks good.
- Check `run_status_imu.json` as in section 2.5.
- If `load_dataset` reports a camera count that differs from `calibration.json`, `--cam-topics` is missing or differs from step 1.
- `load_dataset` reuses detected corners and poses only when `calib-cam-imu_dataset_stamp.txt` in the result folder matches the bag, the grid and `--cam-topics`. Otherwise it says so and `detect_corners` must be pressed again.
- The four IMU noise and bias values must be finite and above 0.
- `init_cam_imu` needs a recording that rotates about all three axes with a gyro that recorded it, and refuses one that does not.
- A `calibration.json` with a camera time offset longer than the recording, for another image size, or made with other `--cam-topics` is refused at `load_dataset`.
- `basalt_calibrate --cam-topics` writes the list to `calibration_cam_topics.txt` beside `calibration.json`. Delete that file if you replace `calibration.json` by hand.
- `init_opt` leaves out every frame that is less than 100 ms inside the time range of the IMU data, with or without the camera time offset added to its time, and prints how many. It refuses a recording with no frame left.
- `save_calib` needs an `optimize` that worked since the last `init_opt` or `init_cam_imu`.
- `save_calib` replaces `calibration.json` only when the new one is complete, so a failed save keeps the camera result of step 1.
- The `calibration.json` in the result folder decides: a kept camera result gives that run in `runs/`, and a camera-IMU result gives the camera run it started from. If that run was deleted, `load_dataset` refuses.
- A camera `calibration.json` that was edited, copied in, or saved by an older version is used as it is. `save_calib` first keeps it in `runs/` as a camera run.
- A `calibration.json` that is already a camera-IMU result, as in a result folder made before `runs/` existed, is refused. Run the camera step again in a new result folder.
- To go back to an older camera result, delete `run_status.json`, `per_image_reprojection.csv` and `calibration_cam_topics.txt` in the result folder, then copy the files of that run from `runs/` there. A link to a file in `runs/` is refused, because the next save would change the kept result.
- If the terminal says the bag lists more messages than could be read, or that a `.mcap` file is cut short, the bag is damaged or was not closed, and the result rests on the part that is left.
- Image encodings read from a bag: `mono8`, `mono16`, `bgr8`, `rgb8`, `bgra8`, `rgba8`. Frames in another encoding are reported and skipped.

### 2.5 Step 2: IMU Stereo Calibration

This step assumes a global-shutter camera: every corner of an image is taken at the image's one time stamp. With a rolling-shutter camera, such as the IMX577 RGB camera, the row delay goes into the camera time offset and the camera-IMU transform, and nothing in the result shows it. The OAK-FFC-OV9282 mono cameras are global shutter.

Use the **same recording** and **same `--result-path`** as Step 1. This presses the buttons for you, in order, without opening the app:

```bash
cd $DEV_HOME/ros2_ws/build/basalt_ros2
./basalt_calibrate_imu \
  --dataset-path  $DEV_HOME/basalt_calibration/stereo_imu_calibration_record_cb1_01/stereo_imu_calibration_record_cb1_01_0.mcap \
  --dataset-type  mcap \
  --aprilgrid     $DEV_HOME/basalt_calibration/aprilgrid.json \
  --result-path   $DEV_HOME/basalt_calibration/stereo_imu_calibration_results_cb1_01 \
  --gyro-noise-std  0.0005 \
  --accel-noise-std 0.02 \
  --gyro-bias-std   0.0001 \
  --accel-bias-std  0.001 \
  --output-format yaml \
  --gui-press load_dataset detect_corners init_cam_poses init_cam_imu init_opt optimize save_calib \
  --gui-quit
echo "exit code $?"
```

**Check the result:**

```bash
cat $DEV_HOME/basalt_calibration/stereo_imu_calibration_results_cb1_01/run_status_imu.json
```

- Exit code 0: it converged and was saved. 1 or 2: a step failed or did not converge, and nothing was saved.
- `mean_px` is under 2, ideally under 1.
- `gravity_m_s2` is about 9.81.
- The camera-to-IMU translation matches the hardware to within a few millimetres. `T_imu_cam` in `calibration.yaml` holds it: `px`, `py` and `pz` are the position of each camera along the axes of the IMU, in metres.
- To compare with another result, such as a repeat run or an older calibration, print the difference in every field. Either file can be `.json` or `.yaml`:

```bash
cd $DEV_HOME/ros2_ws/src/basalt_ros2
python3 scripts/compare_calib.py <result folder>/calibration.json <other result folder>/calibration.json
```

**IMU noise parameters** (Basalt continuous-time model, do not copy Kalibr values directly). The BNO086 row is the default when the flags are left out. Use the OAK-FFC-3P row if you are following the worked example; otherwise use your own IMU's datasheet noise densities, or the BMI160 row as a generic reference point:

| IMU | `--gyro-noise-std` | `--accel-noise-std` | `--gyro-bias-std` | `--accel-bias-std` |
| --- | --- | --- | --- | --- |
| BNO086 (OAK-FFC-3P) | 0.0005 | 0.02 | 0.0001 | 0.001 |
| BMI160 (TUM-VI/EuRoC) | 0.000282 | 0.016 | 0.0001 | 0.001 |

> Do not set `gyro-noise-std` above 0.002. It de-weights gyroscope measurements and prevents rotation constraints.

**Or use the app.** Leave out `--gui-press` with its button names, and `--gui-quit`, then tick "This is the board I filmed" and press RUN IMU STEP on the "Camera + IMU calibration" tab. It does the same steps in order, the second solve for the camera time offset included.

In the app's plots, the fitted accelerometer, gyroscope and position lines should follow the measured points.

#### Both steps in one command, with no screen

For a robot reached over SSH. Runs step 1, then step 2 when step 1 converged. It reads the recording twice, once for each step, and holds one copy in memory at a time.

```bash
cd $DEV_HOME/ros2_ws/build/basalt_ros2
./basalt_calibrate --no-gui --with-imu \
  --dataset-path  $DEV_HOME/basalt_calibration/stereo_imu_calibration_record_cb1_01/stereo_imu_calibration_record_cb1_01_0.mcap \
  --dataset-type  mcap \
  --aprilgrid     $DEV_HOME/basalt_calibration/aprilgrid.json \
  --result-path   $DEV_HOME/basalt_calibration/stereo_imu_calibration_results_cb1_01 \
  --cam-types     pinhole-radtan8 pinhole-radtan8 \
  --gyro-noise-std  0.0005 \
  --accel-noise-std 0.02 \
  --gyro-bias-std   0.0001 \
  --accel-bias-std  0.001 \
  --output-format yaml
echo "exit code $?"
```

Check `run_status.json` and `run_status_imu.json` as in sections 2.4 and 2.5.

### 2.6 Step 3: Merge Calibrations and Generate Deployment Files

Merges the stereo+IMU and 3-camera calibrations into a single combined file, keeping `rpmax` and each camera's vignette, and generates `camera_info_manager` YAMLs so the camera driver publishes the Basalt-derived calibration instead of the device's own EEPROM calibration (which is stale on shipped robots). This step and the script below are written against the OAK-FFC-3P three-camera layout; a different camera count or layout needs the script adapted.

Name the `--output-dir` after the robot ID, date, and camera rig so results are traceable. The four filenames inside are always fixed. The folder name is the label.

```bash
python3 $DEV_HOME/ros2_ws/src/basalt_ros2/scripts/generate_calibration_files.py \
  --stereo-imu $DEV_HOME/basalt_calibration/stereo_imu_calibration_results_cb1_01/calibration.yaml \
  --three-cam  $DEV_HOME/basalt_calibration/stereo_rgb_calibration_record_cb1_01_results/calibration.yaml \
  --output-dir $DEV_HOME/ros2_ws/src/basalt_ros2/config/calibration/cb01_20260601_down_calibration
```

Output folder convention: `<robot-id>_<YYYYMMDD>_<rig>_calibration`.

The scripts need NumPy, SciPy, PyYAML and OpenCV, which `rosdep install` brings in. `generate_stereo_camera_info.py` is tested with OpenCV 4.6, the ROS Jazzy version, and with OpenCV 5.0.

```text
config/calibration/
├── cb01_oak_ffc_3p_stereo_imu_calibration.yaml    ← raw stereo+IMU input (recorded)
├── cb01_oak_ffc_3p_rgb_stereo_calibration.yaml    ← raw 3-cam input (recorded)
└── cb01_20260601_down_calibration/                ← output folder
    ├── basalt_calibration.yaml                    ← Basalt VIO node
    ├── left_camera_info.yaml                      ← depthai-ros left camera_info
    ├── right_camera_info.yaml                     ← depthai-ros right camera_info
    └── rgb_camera_info.yaml                       ← depthai-ros RGB camera_info
```

Script confirms the merge is sane and reports all output files:

```text
Left camera fx agreement: ~0.04%   (< 5% expected)
Left-to-RGB baseline:     ~61.5 mm (OAK-FFC-3P: ~60 mm)
Stereo baseline:          ~120 mm  (OAK-FFC-3P: ~120 mm)

Basalt calibration: config/calibration/cb01_20260601_down_calibration/basalt_calibration.yaml
  cam0: left  (pinhole-radtan8, 640x400)
  cam1: right (pinhole-radtan8, 640x400)
  cam2: rgb   (pinhole-radtan8, 3840x2160)
  IMU:  99.8 Hz

Camera info YAMLs (camera_info_manager format):
  left   config/calibration/cb01_20260601_down_calibration/left_camera_info.yaml   (640x400, rational_polynomial)
  right  config/calibration/cb01_20260601_down_calibration/right_camera_info.yaml  (640x400, rational_polynomial)
  rgb    config/calibration/cb01_20260601_down_calibration/rgb_camera_info.yaml    (3840x2160, rational_polynomial)
```

The script computes `T_imu_rgb = T_imu_left * T_left_rgb` by chaining the left camera's IMU-frame pose (from stereo+IMU) with the left-to-RGB relative transform (from 3-camera calibration). All IMU parameters (biases, noise, time offset) come from the stereo+IMU calibration. The `camera_info_manager` YAMLs are loaded by depthai-ros at launch via `i_calibration_file`, replacing the EEPROM calibration (which is stale on shipped robots).

### 2.7 Deploy and Verify

Copy the four files from the labeled results folder to the robot's active calibration directory, then back them up to the fallback location. The launch stack tries `calibration/down/` first and falls back to `CoralBot-Config/cameras/` automatically. EEPROM is never used, since it is stale on shipped robots.

```bash
# Deploy to active calibration directory
cp $DEV_HOME/ros2_ws/src/basalt_ros2/config/calibration/cb01_20260601_down_calibration/* \
   /home/nvidia/CoralBot-Data/calibration/down/

# Back up to fallback location
cp /home/nvidia/CoralBot-Data/calibration/down/* \
   /home/nvidia/CoralBot-Config/cameras/
```

Verify the active directory contains all four files:

```bash
ls /home/nvidia/CoralBot-Data/calibration/down/
# basalt_calibration.yaml
# left_camera_info.yaml
# right_camera_info.yaml
# rgb_camera_info.yaml
```

After launching the full stack, confirm depthai is using the Basalt calibration (not EEPROM):

```bash
ros2 topic echo /oak/left/camera_info --once
# distortion_model: rational_polynomial
# d: (8 values matching basalt_calibration.yaml cam0 k1..k6)
```

The VIO node detects format by file extension. Pass either path to `calib_path`.

---

## 3. Running

**Terminal 1 - Camera driver (OAK-FFC-3P example):**

```bash
cd $DEV_HOME/ros2_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch depthai_ros_driver_v3 driver.launch.py \
  params_file:=$DEV_HOME/ros2_ws/src/basalt_ros2/config/depthai-ros/oak_ffc_3p_vio.yaml \
  camera_model:=OAK-FFC-3P
```

**Terminal 2 - VIO node**, with the calibration from section 2.5:

```bash
cd $DEV_HOME/ros2_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run basalt_ros2 visual_odometry_node \
  --ros-args \
  -p calib_path:=$DEV_HOME/basalt_calibration/stereo_imu_calibration_results_cb1_01/calibration.yaml \
  -p config_path:=$DEV_HOME/ros2_ws/src/basalt_ros2/config/basalt_ros2/vio_config.yaml \
  -p imu_topic:=/oak/imu/data \
  -p left_image_topic:=/oak/left/image_raw \
  -p right_image_topic:=/oak/right/image_raw \
  -p publish_cloud:=true \
  -p publish_images:=true
```

**Terminal 3 - Foxglove visualisation:**

```bash
cd $DEV_HOME/ros2_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

After about 0.3 s of stable tracking, `/basalt_vio/status` publishes `data: true` and `/odometry` begins publishing valid poses.

If you are running a camera other than the OAK-FFC-3P, replace Terminal 1 with your own driver's launch command and skip straight to section 3.1 for the VIO node topic and encoding requirements.

### 3.1 Porting to other cameras and IMUs

The VIO node itself has no dependency on DepthAI or the OAK-FFC-3P. It subscribes to plain `sensor_msgs/Image` and `sensor_msgs/Imu` topics, so any driver publishing those message types on a synchronized stereo pair plus an IMU stream will work. This path is documented but only the OAK-FFC-3P rig above has actually been tested end to end, so treat the steps below as a starting point and expect to tune calibration and VIO parameters for your own sensor.

**1. Your camera driver must publish these topics:**

| Topic | Message type | Notes |
|---|---|---|
| Left stereo image | `sensor_msgs/Image` | Time-synchronized with right. See supported encodings below. |
| Right stereo image | `sensor_msgs/Image` | Same resolution and encoding as left. |
| IMU | `sensor_msgs/Imu` | `linear_acceleration` and `angular_velocity` populated. |

**Supported image encodings** (from `src/device/ros_camera.cpp`): `mono8`, `8UC1`, `mono16`, `16UC1`, `bgr8`, `rgb8`, `rgba8`, `bgra8`. Colour encodings are converted to grayscale internally before optical flow runs. Any other encoding is a fatal `Unsupported image encoding` error at the first frame.

**2. Pass your topic names to the VIO node** (Terminal 2):

```bash
ros2 run basalt_ros2 visual_odometry_node \
  --ros-args \
  -p calib_path:=/path/to/your/calibration.yaml \
  -p config_path:=$DEV_HOME/ros2_ws/src/basalt_ros2/config/basalt_ros2/vio_config.yaml \
  -p imu_topic:=/your/imu/data \
  -p left_image_topic:=/your/left/image_raw \
  -p right_image_topic:=/your/right/image_raw
```

**3. Run calibration for your hardware.** Follow section 2 with your own recording, substituting your own driver's launch command and topic names for the OAK-specific ones shown there. The output `calibration.yaml` format is identical regardless of camera. The only IMU-specific values are the noise/bias priors passed to `basalt_calibrate_imu`. Use your IMU datasheet's noise density figures, or start from the BMI160 reference row in section 2.5 and tune from there.

**4. Camera info rescaling, if you use `CalibrationPublisherNode`.** Its optional `depthai_config_path` parameter reads a DepthAI driver YAML (`/oak` -> `ros__parameters` -> `left`/`right`/`rgb` -> `i_width`/`i_height`) to rescale calibrated intrinsics when the driver's output resolution differs from the resolution used during calibration. This schema is specific to depthai-ros. If your driver is not DepthAI, leave `depthai_config_path` empty; the node then publishes the calibration's own intrinsics unscaled, which is correct as long as you calibrated at the same resolution the driver outputs.

---

## 4. ROS2 Topics

| Topic | Type | Always | Description |
|---|---|---|---|
| `/odometry` | `nav_msgs/Odometry` | Yes | Primary VIO output. Pose of `base_link` (left camera) in `odom` (world). Identity pose during startup/reset; valid pose+velocity once healthy. |
| `/basalt_vio/status` | `std_msgs/Bool` | Yes | `true` = VIO healthy and publishing valid odometry. Gate navigation on this. |
| `/basalt_vio/keypoint_ratio` | `std_msgs/Float32` | Yes | Ratio of VIO-confirmed 3D landmarks to optically-tracked 2D features in left camera [0-1]. Healthy >= 0.5; warns below 0.2. |
| `/basalt_vio/keypoint_stats` | `basalt_ros2/KeypointStats` | Yes | Per-camera tracking counts: `ratio`, `tracked_left`, `tracked_right`, `confirmed_left`, `confirmed_right`. Use for stereo balance and lighting diagnostics. |
| `/keypoints` | `sensor_msgs/PointCloud2` | `publish_cloud:=true` | Active 3D landmark positions in `base_link` (left camera) frame. Each point is `(x, y, z)` float32. |
| `/basalt_vio/left/image_annotated` | `sensor_msgs/Image` | `publish_images:=true` | Left frame with keypoints overlaid. Purple hollow ring = optically tracked 2D feature; pink filled dot = VIO-confirmed 3D landmark. |
| `/basalt_vio/right/image_annotated` | `sensor_msgs/Image` | `publish_images:=true` | Same annotation as left. Fewer pink dots expected, since the left camera is the primary host frame; right-camera confirmed dots only appear when a left-hosted landmark is also stereo-matched to the right camera. |
| TF: `odom` -> `base_link` | TF2 | `publish_transform:=true` | VIO pose as TF transform. Not broadcast during startup. |

**Keypoint dot legend:**

| Symbol | Color | Meaning |
|---|---|---|
| Hollow ring | Purple | Optically tracked 2D feature. Optical flow found it this frame; no 3D position yet. |
| Filled circle | Pink | VIO-confirmed 3D landmark. Triangulated by the sliding-window estimator and reprojected. |

The OAK-FFC-3P example publishes these topic names verbatim, `/oak/left/image_raw` and so on, only in section 2 and 3's example commands. The table above lists what `basalt_ros2` itself publishes, which is the same regardless of camera hardware.

---

## 5. Parameters

### 5.1 Node Parameters (`--ros-args -p`)

| Parameter | Default | Description |
|---|---|---|
| `calib_path` | `""` | Path to calibration file (`.json` or `.yaml`). **Required.** An empty, unreadable or single-camera file is a fatal startup error; the node no longer falls back to a stub calibration. |
| `config_path` | `""` | Path to VIO config file. Built-in defaults used if empty. |
| `left_image_topic` | `/oak/stereo/left/image` | Left camera topic. This default does not match a working OAK topic and must be overridden; the OAK-FFC-3P example above overrides it to `/oak/left/image_raw`. On other hardware, set it to your own left image topic. |
| `right_image_topic` | `/oak/stereo/right/image` | Right camera topic. Same caveat as `left_image_topic`: override to `/oak/right/image_raw` for the OAK example, or your own right image topic otherwise. |
| `imu_topic` | `""` | IMU topic. Empty = visual-odometry-only mode (no IMU). |
| `odom_frame` | `odom` | TF parent frame. |
| `base_frame` | `base_link` | TF child frame. |
| `publish_transform` | `true` | Broadcast TF. Set `false` if another node owns the TF tree. |
| `publish_cloud` | `true` | Publish 3D landmark point cloud. |
| `publish_images` | `true` | Publish annotated stereo images. |
| `thread_limit` | `0` | Max TBB threads. `0` = all cores. |
| `odom_watchdog_timeout_ms` | `5000` | Log FREEZE warning if no odometry for this many ms. Diagnostic only. |

#### Calibration publisher parameters

`basalt::CalibrationPublisherNode` is a separate component that republishes the calibration file as `sensor_msgs/CameraInfo`. It takes its own parameters.

| Parameter | Default | Description |
|---|---|---|
| `calib_path` | `""` | Path to the calibration file to publish. Required. |
| `depthai_config_path` | `""` | Optional DepthAI driver config, used to rescale intrinsics when the driver output resolution differs from the calibrated one. Leave empty on non-DepthAI hardware; intrinsics are then published unscaled. |
| `left_camera_info_topic` | `/basalt/left/camera_info` | Topic for the left `CameraInfo`. |
| `right_camera_info_topic` | `/basalt/right/camera_info` | Topic for the right `CameraInfo`. |
| `rgb_camera_info_topic` | `/basalt/rgb/camera_info` | Topic for the RGB `CameraInfo`. Only published when the calibration contains a third camera. |
| `publish_interval_hz` | `10` | Publish rate. Values below 1 are clamped to 1 with a warning. |

### 5.2 VIO Config (`config/basalt_ros2/vio_config.yaml`)

Edit this file to tune algorithm behaviour. Pass via `-p config_path:=...`.

#### Optical Flow

| Parameter | Default | Description |
|---|---|---|
| `optical_flow_type` | `multiscale_frame_to_frame` | Tracker variant. `multiscale_frame_to_frame` adds sub-pixel refinement (about 10% more CPU). |
| `optical_flow_detection_grid_size` | `10` | Grid cell size (px) for FAST corner detection. Smaller = denser features. 640x400, grid=10 gives about 2560 cells. Clamped to the range 1 to the image width; it is a divisor, so 0 would crash the detector. |
| `optical_flow_max_features` | `200` | Global feature cap per frame. `0` = unlimited. Recommended 200-400 on Raspberry Pi 5. |
| `optical_flow_fast_threshold` | `40` | FAST corner detector initial threshold. Halves adaptively to floor=5. Lower = detects weaker gradients. No extra CPU when `max_features` cap is active. |
| `optical_flow_max_recovered_dist2` | `0.04` | Forward-backward round-trip error threshold (px squared). Lower = stricter. |
| `optical_flow_pattern` | `50` | LKT patch sampling pattern. Valid: 24, 50, 51, 52 only (invalid = abort). |
| `optical_flow_max_iterations` | `8` | Lucas-Kanade iterations per pyramid level. Above 8 gives diminishing returns. |
| `optical_flow_levels` | `4` | Pyramid depth (4 = 5 scales). More levels handle faster motion at higher CPU cost. |
| `optical_flow_epipolar_error` | `0.007` | Stereo epipolar constraint threshold (normalized coords). |
| `optical_flow_skip_frames` | `2` | Forward every Nth frame to VIO. 2 = VIO gets about 15 Hz from a 30 Hz camera. Minimum 1; lower values are clamped with a warning, because this is a divisor and 0 raises SIGFPE. |
| `optical_flow_stereo_seed_disparity` | `0.0` | Initial horizontal disparity (px) used to seed the stereo Lucas-Kanade search. `0.0` disables seeding. Useful when true disparity exceeds the tracker's capture range, roughly +/-80 px. |

#### Sliding Window / Keyframe

| Parameter | Default | Description |
|---|---|---|
| `vio_max_states` | `3` | Max IMU states in active window. |
| `vio_max_kfs` | `7` | Max keyframes retained. Reduce to 5 on embedded hardware. |
| `vio_min_frames_after_kf` | `1` | Min frames between new keyframes. `1` = aggressive. |
| `vio_new_kf_keypoints_thresh` | `0.7` | New keyframe when map-connected landmark ratio drops below this. |
| `vio_kf_marg_feature_ratio` | `0.1` | KF removable when this fraction of its landmarks are still tracked. |
| `vio_marg_lost_landmarks` | `true` | Remove invisible landmarks before marginalization. |

#### Optimization

| Parameter | Default | Description |
|---|---|---|
| `vio_linearization_type` | `ABS_QR` | Solver method. `ABS_QR` most stable (recommended). `ABS_SC` / `REL_SC` faster but noisier. |
| `vio_sqrt_marg` | `true` | Square-root marginalization form. Required when using float precision. |
| `vio_max_iterations` | `7` | Max LM iterations per frame. |
| `vio_obs_std_dev` | `0.5` | Observation noise std-dev. Raise to 1.0 with poor calibration. |
| `vio_obs_huber_thresh` | `1.0` | Huber loss threshold. Lower = more aggressive outlier rejection. |
| `vio_min_triangulation_dist` | `0.03` | Minimum baseline (m) to triangulate a landmark. 3 cm suits slow AUV. |
| `vio_enforce_realtime` | `true` | Drop frames when VIO falls behind. Set `false` for bag replay. |
| `vio_use_lm` | n/a | Present in `VioConfig` but not read by this build; every use site is commented out. Setting it has no effect. |
| `vio_scale_jacobian` | n/a | Present in `VioConfig` but not read by this build; every use site is commented out. Setting it has no effect. |

#### Levenberg-Marquardt Damping

| Parameter | Default | Description |
|---|---|---|
| `vio_lm_lambda_initial` | `1e-4` | Starting damping factor. Lower = more Newton-like initial step. |
| `vio_lm_lambda_min` | `1e-6` | Floor on lambda. |
| `vio_lm_lambda_max` | `1e2` | Ceiling on lambda. Optimization fails for the frame if exceeded. |

#### Initialization Priors

| Parameter | Default | Description |
|---|---|---|
| `vio_init_pose_weight` | `1e8` | Weight on initial position/yaw. Strong, locks first frame to origin. |
| `vio_init_ba_weight` | `1e1` | Weight on initial accel bias. Weak, allows fast calibration. |
| `vio_init_bg_weight` | `1e2` | Weight on initial gyro bias. |

#### VIO Health Tracking

These are read by the ROS2 node only. Basalt itself ignores them.

| Parameter | Default | Description |
|---|---|---|
| `vio_debug` | `false` | Enable Basalt solver verbosity (`[LINEARIZE]`/`[EVAL]` output every VIO frame). Expensive, use only for solver debugging. |
| `vio_node_debug` | `true` | Enable node-level structured health log throttled to 10 s: `kp=0.19 (46/239 L \| 22/239 R) \| speed=0.003m/s \| health: kp=OK vel=OK accel=FAIL`. Independent of `vio_debug`. |
| `vio_extended_logging` | `false` | Enable extended Basalt internal logging for offline analysis. |
| `vio_health_min_keypoints` | `1` | Minimum active 3D landmarks. Below this = keypoint health failure. |
| `vio_health_max_velocity` | `1.5` | Max expected speed (m/s). Exceeding this = velocity health failure. Set to rated top speed times 1.5. |
| `vio_health_max_acceleration` | `2.0` | Max kinematic acceleration (m/s^2) before acceleration health fails. Computed as the body-frame velocity delta divided by the real timestep between the two VIO states, so the threshold no longer changes meaning with the frame rate. The first state after a reset seeds the previous velocity and is not itself checked. Triggers from noisy VIO estimates when keypoint quality is low, not real motion. |
| `vio_health_startup_duration` | `0.3` | Seconds all criteria must stay healthy before first pose is published. |
| `vio_health_keypoint_timeout` | `1.0` | Seconds below `vio_health_min_keypoints` before runtime reset fires. Increase for featureless scenes. |

#### Recovery and Restart

These are read by the ROS2 node only, like the health keys above. Every default reproduces the behaviour the node had before these keys existed, so adding them to a config file changes nothing until you set one. They are read and range-checked at startup; the mechanisms they drive land stage by stage, so check the startup log line `Recovery params: ...` to confirm what the node actually picked up.

| Parameter | Default | Description |
|---|---|---|
| `vio_restart_min_features` | `0` | Minimum tracked features required before the node builds a VIO estimator after a reset. `0` disables the gate. Roughly 100 separates a healthy scene from a vision outage on a downward-looking rig. |
| `vio_restart_feature_timeout` | `0.0` | Seconds to wait for `vio_restart_min_features` before building the estimator anyway. `0.0` waits indefinitely. About 6 s is a reasonable setting, since marginal scenes often converge even when the flow looks thin. |
| `vio_publish_invalid_odometry` | `true` | Publish `/odometry` regardless of whether startup criteria were met. Set `false` to suppress poses until the health trackers agree the estimate is usable. TF, timestamps and health bookkeeping continue either way. |
| `vio_stats_log_period` | `0.0` | Seconds between bag-time statistics log lines carrying track counts, match ratio and speed. `0.0` turns the logging off. Buckets use message time, not wall clock, so two runs over the same bag are comparable. |
| `init_imu_window_reset` | `-1.0` | Gravity-initialisation averaging window (s) used only on a warm restart, where IMU bias is already known. Negative means use the same window as a cold start. |

#### Inherited upstream keys

`VioConfig` carries seventeen `mapper_*` members (`mapper_bow_num_bits`, `mapper_detection_num_points`, `mapper_frames_to_match_threshold`, `mapper_lm_lambda_max`, `mapper_lm_lambda_min`, `mapper_max_hamming_distance`, `mapper_min_matches`, `mapper_min_track_length`, `mapper_min_triangulation_dist`, `mapper_no_factor_weights`, `mapper_num_frames_to_match`, `mapper_obs_huber_thresh`, `mapper_obs_std_dev`, `mapper_ransac_threshold`, `mapper_second_best_test_ratio`, `mapper_use_factors` and `mapper_use_lm`). They belong to upstream basalt's mapping and loop-closure path, which this node does not run, so setting them has no effect here.

### 5.3 Pipeline Buffer Constants (requires rebuild)

These are hardcoded in source. Edit and rebuild with `MAKEFLAGS="-j1 -l1" colcon build --packages-select basalt_ros2 --cmake-args -DBASALT_INSTANTIATIONS_FLOAT=ON`.

| Constant | File | Default | Description |
|---|---|---|---|
| `input_queue` capacity | `src/node/visual_odometer_node.cpp` | `10` | Camera to optical flow queue. Increase to 20 if `"Optical flow input queue full"` warnings appear. |
| `out_state_queue_` capacity | `src/node/visual_odometer_node.cpp` | `30` | VIO to odometry publisher queue. Increase to 60 if `/odometry` rate stalls. |
| `out_vis_queue_` capacity | `src/node/visual_odometer_node.cpp` | `30` | VIO to visualisation queue. |
| Camera frame buffer | `src/device/ros_camera.cpp` | `5` | Rolling buffer between image subscriber and camera thread. |
| IMU sample buffer | `src/device/ros_imu.cpp` | `100` | Rolling buffer between IMU subscriber and camera thread, about 0.5 s at 200 Hz. |

---

## 6. Bag / MCAP Playback

Run the VIO node against a pre-recorded bag for benchmarking or offline evaluation. This works the same regardless of which camera or IMU recorded the bag.

**Step 1 - Inspect the bag:**

```bash
ros2 bag info /path/to/recording.mcap
```

Identify left image topic, right image topic, and IMU topic.

**Step 2 - Disable realtime enforcement** (prevents frame drops during playback):

```bash
cd $DEV_HOME/ros2_ws/src/basalt_ros2/config/basalt_ros2
cp vio_config.yaml vio_config_replay.yaml
```

In `vio_config_replay.yaml`, set:

```yaml
vio_enforce_realtime: false
optical_flow_skip_frames: 1  # 1 processes every frame; never set this to 0, it is a divisor
```

**Step 3 - Play bag and run VIO:**

```bash
# Terminal 1
source /opt/ros/jazzy/setup.bash
ros2 bag play /path/to/recording.mcap --clock

# Terminal 2
cd $DEV_HOME/ros2_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run basalt_ros2 visual_odometry_node \
  --ros-args \
  -p calib_path:=$DEV_HOME/ros2_ws/src/basalt_ros2/config/calibration/calibration.yaml \
  -p config_path:=$DEV_HOME/ros2_ws/src/basalt_ros2/config/basalt_ros2/vio_config_replay.yaml \
  -p imu_topic:=/imu/data \
  -p left_image_topic:=/camera/left/image_raw \
  -p right_image_topic:=/camera/right/image_raw \
  -p publish_cloud:=true \
  -p publish_images:=true
```

**Converting a ROS 1 bag to MCAP** (no ROS 1 required):

```bash
pip3 install rosbags

# Convert to ROS 2 SQLite bag
rosbags-convert my_recording.bag --dst my_ros2_bag

# Optional: convert to MCAP (for Foxglove direct open)
cat > convert_config.yaml << 'EOF'
output_bags:
  - uri: my_final_mcap
    storage_id: mcap
EOF
ros2 bag convert my_ros2_bag convert_config.yaml
```

---
## 7. Acknowledgements

None of this is mine. I've built it on the foundation of these big brains.

This package wraps the [Basalt](https://gitlab.com/VladyslavUsenko/basalt) library by Vladyslav Usenko et al. at TU Munich. Please cite their work if using this in research:

- **Visual-Inertial Mapping with Non-Linear Factor Recovery.** V. Usenko, N. Demmel, D. Schubert, J. Stückler, D. Cremers. *IEEE RA-L 2020*. [DOI:10.1109/LRA.2019.2961227](https://doi.org/10.1109/LRA.2019.2961227).
- **Square Root Marginalization for Sliding-Window Bundle Adjustment.** N. Demmel et al. *ICCV 2021*. [arXiv:2109.02182](https://arxiv.org/abs/2109.02182).
- **The Double Sphere Camera Model.** V. Usenko, N. Demmel, D. Cremers. *3DV 2018*. [DOI:10.1109/3DV.2018.00069](https://doi.org/10.1109/3DV.2018.00069).
- **The TUM VI Benchmark.** D. Schubert et al. *IROS 2018*. [DOI:10.1109/IROS.2018.8593419](https://doi.org/10.1109/IROS.2018.8593419).

A huge thank you to [Matthew Tavatgis (Matt-Tav)](https://github.com/Matt-Tav) whose basalt_ros ROS1 library was the framework for this package. His original work provided:

- The ROS device abstraction pattern, the `RosCameraDevice` and `RosImuDevice` classes that bridge ROS subscribers into Basalt's internal data structures.
- The visual odometer node architecture, the subscriber/publisher layout, threading model, and queue design that drives the VIO pipeline.
- The VIO health monitoring concept, the startup gating and runtime health-check approach that prevents publishing garbage poses during initialisation and after tracking failures.

---

## 8. Want to Support Me

If you use this for your own work, and you're not a student (always free for students), and you want to thank me, feel free to buy me a [ST-VIS-25 spectrometer](https://www.oceanoptics.com/spectrometer/st-vis/), or a [Headwall hyperspectral MV.C VNIR camera](https://www.automate.org/products/headwall-photonics/mv-c-vnir) or a [Specim FX10 Hyperspectral Camera](https://www.specim.com/products/specim-fx10/), or a [OAK 4 CS Global Shutter camera](https://shop.luxonis.com/products/oak-4-cs?Sensor+=OG05B10) so I can keep making cool open source stuff in my spare time.

<a href="https://www.buymeacoffee.com/orcaengineer" target="_blank"><img src="https://cdn.buymeacoffee.com/buttons/v2/default-yellow.png" alt="Buy Me A Coffee" style="height: 60px !important;width: 217px !important;" ></a>

---

## 9. Disclaimer

**This is a hobby project built in my spare time after work. Use at your own risk.**

This software has been tested on a Raspberry Pi 5 16Gb with a Luxonis OAK-FFC-3P camera rig in a controlled indoor environment. **It has not been validated on large datasets, long-duration missions, or safety-critical applications.** There are likely bugs. Calibration-sensitive parameters may need tuning for your hardware.

Redistribution and use in source and binary forms, with or without modification, are permitted under the BSD 3-Clause License (see source file headers). This software is provided **"AS IS"**, without warranty of any kind, express or implied, including but not limited to the warranties of merchantability, fitness for a particular purpose, and non-infringement. In no event shall the authors or copyright holders be liable for any claim, damages, or other liability, whether in an action of contract, tort, or otherwise, arising from, out of, or in connection with the software or the use or other dealings in the software.
