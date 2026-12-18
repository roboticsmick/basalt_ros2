#!/usr/bin/env python3
#
# Merges a stereo+IMU calibration with a 3-camera calibration and writes
# all deployment files needed by the CoralBot VIO pipeline:
#
#   basalt_calibration.yaml   — Basalt VIO format
#                               cam0=left, cam1=right, cam2=RGB + IMU params
#   left_camera_info.yaml     — camera_info_manager YAML for depthai left camera
#   right_camera_info.yaml    — camera_info_manager YAML for depthai right camera
#   rgb_camera_info.yaml      — camera_info_manager YAML for depthai RGB camera
#
# All four files are written to --output-dir (e.g. ~/CoralBot-Config/cameras).
# depthai-ros reads the camera_info YAMLs at launch via i_calibration_file,
# replacing the EEPROM calibration with the Basalt-derived values.
#
# The merge computes T_imu_rgb by chaining:
#   T_left_rgb = T_imu_left_3cam^{-1} * T_imu_rgb_3cam
#   T_imu_rgb  = T_imu_left_stereo    * T_left_rgb
#
# Camera index defaults (OAK-FFC-3P):
#   Stereo+IMU:  cam0=left, cam1=right
#   3-camera:    cam0=left, cam1=RGB, cam2=right
#

import argparse
import json
import os
import re

import numpy as np
import yaml
from scipy.spatial.transform import Rotation


class CalibYamlLoader(yaml.SafeLoader):
    """SafeLoader that also reads 1e-08 as a float.

    WHY: basalt_calibrate writes some doubles with no decimal point, such as
    1e-08, and YAML 1.1, which PyYAML follows, reads those as strings.
    """


CalibYamlLoader.add_implicit_resolver(
    'tag:yaml.org,2002:float',
    re.compile(r'^[-+]?[0-9]+(?:\.[0-9]*)?[eE][-+]?[0-9]+$'),
    list('-+0123456789'))


# ---------------------------------------------------------------------------
# Calibration I/O
# ---------------------------------------------------------------------------

def load_calib(path):
    ext = os.path.splitext(path)[1].lower()
    with open(path, 'r') as f:
        if ext in ('.yaml', '.yml'):
            return yaml.load(f, Loader=CalibYamlLoader)
        else:
            return json.load(f)['value0']


def merged_vignette(stereo, three_cam, si_left, si_right, tc_rgb):
    """Vignette entries of the three output cameras, or [] unless both inputs have one per camera.

    Basalt holds one vignette spline per camera, by camera index.
    """
    # WHY: the stereo file's list was copied whole, so a three-camera result
    # got two entries, and the left camera's could land on the wrong camera.
    sv, tv = stereo.get('vignette', []), three_cam.get('vignette', [])
    if len(sv) != len(stereo['intrinsics']) or len(tv) != len(three_cam['intrinsics']):
        return []
    return [sv[si_left], sv[si_right], tv[tc_rgb]]


def save_calib(data, path):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    ext = os.path.splitext(path)[1].lower()
    if ext in ('.yaml', '.yml'):
        # WHY: rpmax was dropped here, so the node computed its own valid image
        # area from the YAML and loaded a different camera than from the JSON.
        with open(path, 'w') as f:
            yaml.dump(data, f, default_flow_style=False, sort_keys=False)
    else:
        with open(path, 'w') as f:
            json.dump({'value0': data}, f, indent=4)


# ---------------------------------------------------------------------------
# SE3 helpers
# ---------------------------------------------------------------------------

def pose_to_matrix(pose):
    """Convert {px,py,pz,qx,qy,qz,qw} dict to 4x4 homogeneous matrix."""
    t = np.array([pose['px'], pose['py'], pose['pz']])
    q = [pose['qx'], pose['qy'], pose['qz'], pose['qw']]
    R = Rotation.from_quat(q).as_matrix()
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def matrix_to_pose(T):
    """Convert 4x4 homogeneous matrix to {px,py,pz,qx,qy,qz,qw} dict."""
    t = T[:3, 3]
    q = Rotation.from_matrix(T[:3, :3]).as_quat()  # [x, y, z, w]
    return {
        'px': float(t[0]), 'py': float(t[1]), 'pz': float(t[2]),
        'qx': float(q[0]), 'qy': float(q[1]), 'qz': float(q[2]), 'qw': float(q[3]),
    }


# ---------------------------------------------------------------------------
# Validation
# ---------------------------------------------------------------------------

def validate_matching_camera(stereo_intr, three_cam_intr,
                              stereo_res, three_cam_res, label):
    """Warn if the left camera doesn't agree between both calibrations."""
    if stereo_res != three_cam_res:
        print(f'WARNING: {label} resolution mismatch: '
              f'stereo={stereo_res}, 3-cam={three_cam_res}')
    if stereo_intr['camera_type'] != three_cam_intr['camera_type']:
        print(f'WARNING: {label} camera type mismatch: '
              f'stereo={stereo_intr["camera_type"]}, '
              f'3-cam={three_cam_intr["camera_type"]}')
    s_fx = stereo_intr['intrinsics']['fx']
    t_fx = three_cam_intr['intrinsics']['fx']
    rel_diff = abs(s_fx - t_fx) / s_fx * 100.0
    if rel_diff > 5.0:
        print(f'WARNING: {label} fx differs by {rel_diff:.1f}%: '
              f'stereo={s_fx:.2f}, 3-cam={t_fx:.2f}')
    else:
        print(f'  {label} fx agreement: {rel_diff:.2f}%   '
              f'(stereo={s_fx:.2f}, 3-cam={t_fx:.2f})')


# ---------------------------------------------------------------------------
# camera_info_manager YAML generation
# ---------------------------------------------------------------------------

# Use a tagged list subclass so yaml.dump renders data arrays inline.
class _InlineList(list):
    pass


def _inline_list_representer(dumper, data):
    return dumper.represent_sequence(
        'tag:yaml.org,2002:seq', data, flow_style=True)


yaml.add_representer(_InlineList, _inline_list_representer)


def generate_camera_info_yaml(camera_name, intrinsics_entry, resolution, output_path):
    """Write a camera_info_manager YAML for one camera.

    Uses distortion_model=rational_polynomial for pinhole-radtan8 cameras.
    Rectification matrix is identity (raw unrectified images from depthai).
    Projection matrix is [K | 0] — no stereo Tx offset (unrectified frame).
    """
    intr = intrinsics_entry['intrinsics']
    cam_type = intrinsics_entry['camera_type']
    width, height = int(resolution[0]), int(resolution[1])

    fx, fy = intr['fx'], intr['fy']
    cx, cy = intr['cx'], intr['cy']

    K = _InlineList([fx,  0.0, cx,
                     0.0, fy,  cy,
                     0.0, 0.0, 1.0])

    R = _InlineList([1.0, 0.0, 0.0,
                     0.0, 1.0, 0.0,
                     0.0, 0.0, 1.0])

    P = _InlineList([fx,  0.0, cx,  0.0,
                     0.0, fy,  cy,  0.0,
                     0.0, 0.0, 1.0, 0.0])

    if cam_type == 'pinhole-radtan8':
        distortion_model = 'rational_polynomial'
        D = _InlineList([intr['k1'], intr['k2'], intr['p1'], intr['p2'],
                         intr['k3'], intr['k4'], intr['k5'], intr['k6']])
    elif cam_type == 'pinhole':
        distortion_model = 'plumb_bob'
        D = _InlineList([0.0, 0.0, 0.0, 0.0, 0.0])
    else:
        raise ValueError(f'Unsupported camera type: {cam_type}')

    data = {
        'image_width':  width,
        'image_height': height,
        'camera_name':  camera_name,
        'camera_matrix': {
            'rows': 3, 'cols': 3, 'data': K,
        },
        'distortion_model': distortion_model,
        'distortion_coefficients': {
            'rows': 1, 'cols': len(D), 'data': D,
        },
        'rectification_matrix': {
            'rows': 3, 'cols': 3, 'data': R,
        },
        'projection_matrix': {
            'rows': 3, 'cols': 4, 'data': P,
        },
    }

    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    with open(output_path, 'w') as f:
        yaml.dump(data, f, default_flow_style=False, sort_keys=False)

    print(f'  {camera_name:<6} {output_path}  '
          f'({width}x{height}, {distortion_model})')


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description='Merge stereo+IMU and 3-camera calibrations, generate deployment files.',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='''
Camera index defaults (OAK-FFC-3P):
  Stereo+IMU:  cam0=left, cam1=right
  3-camera:    cam0=left, cam1=RGB, cam2=right

Example:
  python3 generate_calibration_files.py \\
    --stereo-imu $DEV_HOME/basalt_calibration/stereo_imu_calibration_results_cb1_01/calibration.yaml \\
    --three-cam  $DEV_HOME/basalt_calibration/stereo_rgb_calibration_record_cb1_01_results/calibration.yaml \\
    --output-dir /home/nvidia/CoralBot-Data/calibration/down
        ''')

    parser.add_argument('--stereo-imu', required=True,
                        help='Stereo+IMU calibration YAML/JSON (Steps 1-2)')
    parser.add_argument('--three-cam', required=True,
                        help='3-camera calibration YAML/JSON (Step 3)')
    parser.add_argument('--output-dir', required=True,
                        help='Directory to write all output files. Use a robot/session-named '
                             'folder to distinguish runs (e.g. cb01_20260601_down_calibration/).')

    # Camera index overrides (defaults match OAK-FFC-3P ordering)
    parser.add_argument('--stereo-left-idx',   type=int, default=0)
    parser.add_argument('--stereo-right-idx',  type=int, default=1)
    parser.add_argument('--three-cam-left-idx', type=int, default=0)
    parser.add_argument('--three-cam-rgb-idx',  type=int, default=1)

    args = parser.parse_args()

    stereo    = load_calib(args.stereo_imu)
    three_cam = load_calib(args.three_cam)

    si_left  = args.stereo_left_idx
    si_right = args.stereo_right_idx
    tc_left  = args.three_cam_left_idx
    tc_rgb   = args.three_cam_rgb_idx

    print('=== Generate Calibration Files ===\n')
    print(f'Stereo+IMU: {len(stereo["T_imu_cam"])} cameras')
    print(f'3-camera:   {len(three_cam["T_imu_cam"])} cameras\n')

    # Sanity check: left camera should roughly agree between both calibrations
    print('Sanity checks:')
    validate_matching_camera(
        stereo['intrinsics'][si_left], three_cam['intrinsics'][tc_left],
        stereo['resolution'][si_left], three_cam['resolution'][tc_left],
        'Left camera')

    # Compute T_imu_rgb: chain left→RGB relative transform into stereo+IMU frame
    T_imu_left_3cam  = pose_to_matrix(three_cam['T_imu_cam'][tc_left])
    T_imu_rgb_3cam   = pose_to_matrix(three_cam['T_imu_cam'][tc_rgb])
    T_left_rgb       = np.linalg.inv(T_imu_left_3cam) @ T_imu_rgb_3cam
    T_imu_left_stereo = pose_to_matrix(stereo['T_imu_cam'][si_left])
    T_imu_rgb_merged = T_imu_left_stereo @ T_left_rgb

    # Report geometry
    t_left_rgb = T_left_rgb[:3, 3]
    print(f'\nT_left_rgb translation: [{t_left_rgb[0]:.4f}, '
          f'{t_left_rgb[1]:.4f}, {t_left_rgb[2]:.4f}] m')
    print(f'Left-to-RGB baseline: {np.linalg.norm(t_left_rgb) * 1000:.1f} mm  '
          f'(OAK-FFC-3P: ~60 mm)')

    T_imu_left  = pose_to_matrix(stereo['T_imu_cam'][si_left])
    T_imu_right = pose_to_matrix(stereo['T_imu_cam'][si_right])
    T_left_right = np.linalg.inv(T_imu_left) @ T_imu_right
    print(f'Stereo baseline:      {np.linalg.norm(T_left_right[:3, 3]) * 1000:.1f} mm  '
          f'(OAK-FFC-3P: ~120 mm)')

    # Build merged Basalt calibration
    merged = {
        'T_imu_cam': [
            stereo['T_imu_cam'][si_left],
            stereo['T_imu_cam'][si_right],
            matrix_to_pose(T_imu_rgb_merged),
        ],
        'intrinsics': [
            stereo['intrinsics'][si_left],
            stereo['intrinsics'][si_right],
            three_cam['intrinsics'][tc_rgb],
        ],
        'resolution': [
            stereo['resolution'][si_left],
            stereo['resolution'][si_right],
            three_cam['resolution'][tc_rgb],
        ],
        'calib_accel_bias':  stereo['calib_accel_bias'],
        'calib_gyro_bias':   stereo['calib_gyro_bias'],
        'imu_update_rate':   stereo['imu_update_rate'],
        'accel_noise_std':   stereo['accel_noise_std'],
        'gyro_noise_std':    stereo['gyro_noise_std'],
        'accel_bias_std':    stereo['accel_bias_std'],
        'gyro_bias_std':     stereo['gyro_bias_std'],
        'cam_time_offset_ns': stereo['cam_time_offset_ns'],
        'vignette':          merged_vignette(stereo, three_cam, si_left, si_right, tc_rgb),
    }

    os.makedirs(args.output_dir, exist_ok=True)

    # Write basalt_calibration.yaml
    basalt_out = os.path.join(args.output_dir, 'basalt_calibration.yaml')
    save_calib(merged, basalt_out)
    print(f'\nBasalt calibration: {basalt_out}')
    print(f'  cam0: left  ({stereo["intrinsics"][si_left]["camera_type"]}, '
          f'{stereo["resolution"][si_left][0]}x{stereo["resolution"][si_left][1]})')
    print(f'  cam1: right ({stereo["intrinsics"][si_right]["camera_type"]}, '
          f'{stereo["resolution"][si_right][0]}x{stereo["resolution"][si_right][1]})')
    print(f'  cam2: rgb   ({three_cam["intrinsics"][tc_rgb]["camera_type"]}, '
          f'{three_cam["resolution"][tc_rgb][0]}x{three_cam["resolution"][tc_rgb][1]})')
    print(f'  IMU:  {stereo["imu_update_rate"]:.1f} Hz')

    # Write camera_info_manager YAMLs for depthai-ros
    print('\nCamera info YAMLs (camera_info_manager format):')
    generate_camera_info_yaml(
        'left',
        stereo['intrinsics'][si_left],
        stereo['resolution'][si_left],
        os.path.join(args.output_dir, 'left_camera_info.yaml'))
    generate_camera_info_yaml(
        'right',
        stereo['intrinsics'][si_right],
        stereo['resolution'][si_right],
        os.path.join(args.output_dir, 'right_camera_info.yaml'))
    generate_camera_info_yaml(
        'rgb',
        three_cam['intrinsics'][tc_rgb],
        three_cam['resolution'][tc_rgb],
        os.path.join(args.output_dir, 'rgb_camera_info.yaml'))

    print(f'\nAll files written to: {args.output_dir}')


if __name__ == '__main__':
    main()
