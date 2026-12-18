#!/usr/bin/env python3
#
# BSD 3-Clause License
#
# This file is part of the Basalt project.
# https://gitlab.com/VladyslavUsenko/basalt.git
#
# Copyright (c) 2019-2021, Vladyslav Usenko and Nikolaus Demmel.
# All rights reserved.
#


import argparse
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from generate_calibration_files import load_calib  # noqa: E402

ZERO = 1e-6


def abs_rel(v_0, v_1) -> tuple[float, float]:
    """Norm of the difference, and that as a percentage of the norm of v_0 (nan when v_0 is 0)."""
    diff = float(np.linalg.norm(np.asarray(v_0, dtype=float) - np.asarray(v_1, dtype=float)))
    base = float(np.linalg.norm(np.asarray(v_0, dtype=float)))
    if diff < ZERO:
        return diff, 0.0
    # WHY: the percentage was diff / (base * 100), 10^4 times too small.
    return diff, diff / base * 100.0 if base > 0.0 else float('nan')


def _pose(p: dict) -> tuple[np.ndarray, np.ndarray]:
    t = np.array([p['px'], p['py'], p['pz']])
    r = Rotation.from_quat([p['qx'], p['qy'], p['qz'], p['qw']]).as_rotvec()
    return t, r


def differences(c_0: dict, c_1: dict) -> list[tuple[str, float, float]]:
    """(label, absolute, percent) for every field two calibrations share.

    WHY: the translation compared px and py only, the accelerometer and
    gyroscope bias two of three axes, and the time offset each file with itself.
    """
    out = []
    for i, (p_0, p_1) in enumerate(zip(c_0['T_imu_cam'], c_1['T_imu_cam'])):
        (t_0, r_0), (t_1, r_1) = _pose(p_0), _pose(p_1)
        out.append((f'Camera {i} translation', *abs_rel(t_0, t_1)))
        out.append((f'Camera {i} rotation', *abs_rel(r_0, r_1)))
    for i, (in_0, in_1) in enumerate(zip(c_0['intrinsics'], c_1['intrinsics'])):
        for key, v_0 in in_0['intrinsics'].items():
            if key in in_1['intrinsics']:
                out.append((f'Camera {i} {key}', *abs_rel(v_0, in_1['intrinsics'][key])))
    for name, key, n in (('Accel', 'calib_accel_bias', 9), ('Gyro', 'calib_gyro_bias', 12)):
        out.append((f'{name} bias', *abs_rel(c_0[key][0:3], c_1[key][0:3])))
        out.append((f'{name} scale', *abs_rel(c_0[key][3:n], c_1[key][3:n])))
    for key in ('accel_noise_std', 'gyro_noise_std', 'accel_bias_std', 'gyro_bias_std', 'cam_time_offset_ns'):
        out.append((key, *abs_rel(c_0[key], c_1[key])))
    return out


def main(calib_path_1: str, calib_path_2: str) -> None:
    for label, diff, percent in differences(load_calib(calib_path_1), load_calib(calib_path_2)):
        print(f'{label}:\t{diff:.5f} ({percent:.7f}%)')


def create_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description='Differences between two Basalt calibrations, .json or .yaml')
    parser.add_argument('calib_path_1')
    parser.add_argument('calib_path_2')
    return parser


if __name__ == '__main__':
    args = create_parser().parse_args()
    main(args.calib_path_1, args.calib_path_2)
