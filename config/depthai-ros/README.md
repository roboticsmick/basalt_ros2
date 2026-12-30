# depthai-ros configs, OAK-FFC-3P

Params files for the OAK-FFC-3P on the `depthai_ros_driver_v3` driver. The RGB camera is an IMX577 on CAM_A; the two mono cameras are OV9282 on CAM_B and CAM_C.

| File | Purpose |
| --- | --- |
| `oak_ffc_3p_vio.yaml` | Survey and VIO. The one you launch for a dive. |
| `oak_ffc_3p_rgb_stereo_calibration.yaml` | Records a bag for RGB and stereo intrinsic calibration. RGB is raw at 3840x2160, left and right are 640x400. |
| `oak_ffc_3p_stereo_imu_calibration.yaml` | Records a bag for stereo plus IMU extrinsic calibration. Mono at 640x400 and IMU only, no RGB section. |

Launch any of them the same way.

```bash
ros2 launch depthai_ros_driver_v3 driver.launch.py \
  params_file:=$DEV_HOME/ros2_ws/src/basalt_ros2/config/depthai-ros/oak_ffc_3p_vio.yaml \
  camera_model:=OAK-FFC-3P
```

## The marine RGB baseline

These values are the default for underwater imagery and are carried by both files that have an `rgb` section. They were measured on hardware rather than chosen from the datasheet, because several of this ISP's controls do not do what their names suggest.

| Parameter | Value | Why |
| --- | --- | --- |
| `r_contrast` | 0 | Negative contrast is a gain pivoting on black, not a flattening about mid grey. |
| `r_saturation` | 0 | A colour cast is a white balance problem. Desaturating only discards colour. |
| `r_brightness` | 0, flag off | Destroys colour data. Never raise it. |
| `r_auto_exposure_compensation` | 0 | Neutral is the widest histogram the sensor gives. |
| `r_sharpness` | 0 | Overshoot drives bright edges to 255 and amplifies high ISO noise. |
| `r_luma_denoise` | 2 | Halves the noise for 0.5 percent of the features. |
| `r_chroma_denoise` | 2 | All of the available benefit at no feature cost. |
| `r_whitebalance` | 7000 K | Fixed, so texture blending does not seam. Tune on a grey target. |
| `r_auto_exposure_limit` | 5000 us | Motion blur cap, derived from this camera's own optics. |

### What the measurements showed

Negative contrast does not flatten the tone curve. On one static scene with auto exposure settled, contrast 0 spans 0 to 248 with 0.004 percent of pixels clipped white, while contrast -3 spans only 0 to 105, and -3 and -6 are indistinguishable. Nothing clips at the top to begin with, so the setting buys no highlight headroom and throws away more than half the 8 bit code range.

Brightness is the one control that actively destroys data, and the luma histogram hides it. Per channel clipping at each level, on a frame whose luma histogram still reads as unclipped:

| `r_brightness` | Luma clipped white | At least one channel at 255 |
| --- | --- | --- |
| 0 | 0.000 percent | 0.001 percent |
| +3 | 0.001 percent | 51.98 percent |
| +6 | 0.007 percent | 75.04 percent |

AE compensation is the only clean lever, monotonic with no channel clipping on the negative side. It moves the whole histogram, so highlight headroom is bought one for one with shadow detail. Use single steps.

Denoise, swept at ISO 1600 with the frame mean at 120, measuring ORB keypoints against the median absolute deviation of a Laplacian:

| `r_luma_denoise` | Noise | ORB keypoints |
| --- | --- | --- |
| 0 | 2.22 | 20000 |
| 1 | 1.48 | 20000 |
| 2 | 1.11 | 19910 |
| 3 | 0.37 | 14418 |
| 4 | 0.37 | 11887 |

Level 2 is the knee. Level 3 is the cliff, costing 28 percent of the features for no further noise reduction. Chroma denoise 2 takes the chroma deviation from 10.42 to 8.91 with no keypoint loss at all, and level 4 adds nothing beyond it.

### The exposure cap

`/oak/rgb/camera_info` reports fx of 1547 px at 3840 wide, about 102 degrees horizontal, so motion blur in pixels is:

```
blur_px = speed * exposure * 1547 / altitude
```

At 2 m altitude and the 5000 us cap that gives 0.77 px at 0.2 m/s, 1.16 px at 0.3 m/s and 1.93 px at 0.5 m/s. One pixel is the photogrammetry target, so the cap holds up to roughly 0.3 m/s at 2 m.

**Recompute this before a dive.** Halving the altitude halves the exposure you can afford. If the lights cannot hold ISO below about 800 at 5000 us, add light or slow the transect rather than raising the cap, because blur is unrecoverable and noise is only partly so.

## Calibrate at the resolution you run at

Left and right default to 640x400 in all three files. The calibration tools and the odometry node take any image size, but `visual_odometry_node` does not scale a calibration or check its image size. To use another size, such as 1280x800, copy the files you need, set `i_width` and `i_height` to the same size in each, and calibrate with those.

The RGB camera in `oak_ffc_3p_rgb_stereo_calibration.yaml` is set to 3840x2160, the same as the survey config. Intrinsics depend on the resolution, so a calibration at 1920x1080 would have to be scaled by hand.

It publishes raw images on `/oak/rgb/image_raw`, because `basalt_calibrate` does not read compressed topics. The survey config publishes MJPEG on `/oak/rgb/image_raw/compressed`, so a survey bag cannot be used for calibration.

RGB and the stereo pair are synced for calibration only, and all three are published at the RGB rate, 3 to 4 fps. In the survey config RGB runs unsynced at its own rate.

## Traps

- **Every value is gated by its own `r_set_*` flag.** A value written while that flag is false is stored on the node and never reaches the camera. This is the usual reason a setting looks like it does nothing.
- **`r_set_man_exposure` is a mode switch.** Turning it on disables auto exposure outright, which makes `r_auto_exposure_limit`, `r_auto_exposure_compensation` and the metering region inert with no error.
- **`i_` parameters are read once when the pipeline is built.** Resolution, frame rate, MJPEG quality and topic names cannot be changed at runtime; only `r_` parameters can.
- **The ISP has no HDR, no local tone mapping and no raw output.** Nothing in it adds dynamic range. Clipped 8 bit MJPEG is unrecoverable, so blowout is fixed by angling or diffusing the dive lights, not by a parameter.

## Tuning live

`dev/tools/camera_tuner.py` drives the running driver over `set_parameters`, with sliders for every `r_` parameter and a readout giving mean, percentiles, and both luma and per channel clipping.

```bash
python3 $DEV_HOME/ros2_ws/src/basalt_ros2/dev/tools/camera_tuner.py
```

Press `z` for a 1:1 native crop before judging grain or focus, because the fitted view is roughly a 3x reduction. Press `p` to print the current settings as a block ready to paste back into the `rgb:` section here.

## Still open

- `r_whitebalance` at 7000 K is a reasoned starting point, not a measurement. It is the biggest single lever on colour and can only be settled on a grey target in the water.
- Whether the dive lights hold ISO below 800 at the 5000 us cap is untested. Everything above was measured on a bench.
