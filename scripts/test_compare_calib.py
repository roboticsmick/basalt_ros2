"""Regression tests for compare_calib.py.

Run from src/basalt_ros2: python3 -m pytest scripts/test_compare_calib.py
"""

import copy
import json
import os
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import compare_calib  # noqa: E402

BASE = {
    'T_imu_cam': [{'px': 0.05, 'py': 0.06, 'pz': -0.01, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0}],
    'intrinsics': [{'camera_type': 'pinhole', 'intrinsics': {'fx': 500.0, 'fy': 500.0, 'cx': 320.0, 'cy': 240.0}}],
    'calib_accel_bias': [0.1, 0.2, 0.3] + [0.0] * 6,
    'calib_gyro_bias': [0.01, 0.02, 0.03] + [0.0] * 9,
    'accel_noise_std': [0.02] * 3, 'gyro_noise_std': [0.0005] * 3,
    'accel_bias_std': [0.001] * 3, 'gyro_bias_std': [0.0001] * 3,
    'cam_time_offset_ns': -2276000,
}


def _diffs(changed: dict) -> dict[str, tuple[float, float]]:
    return {label: (a, r) for label, a, r in compare_calib.differences(BASE, changed)}


def test_every_axis_and_the_time_offset_are_compared() -> None:
    """pz, the third bias axis and the second file's time offset each show up in the difference."""
    changed = copy.deepcopy(BASE)
    changed['T_imu_cam'][0]['pz'] += 0.004
    changed['calib_accel_bias'][2] += 0.03
    changed['calib_gyro_bias'][2] += 0.003
    changed['cam_time_offset_ns'] += 1000
    d = _diffs(changed)
    assert d['Camera 0 translation'][0] == pytest.approx(0.004)
    assert d['Accel bias'][0] == pytest.approx(0.03)
    assert d['Gyro bias'][0] == pytest.approx(0.003)
    assert d['cam_time_offset_ns'][0] == pytest.approx(1000)


def test_percentage_is_relative_to_the_first_file() -> None:
    """fx 500 against 505 is 1 percent."""
    changed = copy.deepcopy(BASE)
    changed['intrinsics'][0]['intrinsics']['fx'] = 505.0
    assert _diffs(changed)['Camera 0 fx'] == pytest.approx((5.0, 1.0))
    assert _diffs(copy.deepcopy(BASE))['Camera 0 fx'] == (0.0, 0.0)


def test_json_and_yaml_of_one_calibration_compare_equal(tmp_path: Path, capsys) -> None:
    """A calibration.json and calibration.yaml holding the same values show no difference."""
    (tmp_path / 'c.json').write_text(json.dumps({'value0': BASE}))
    (tmp_path / 'c.yaml').write_text(yaml.safe_dump(BASE))
    compare_calib.main(str(tmp_path / 'c.json'), str(tmp_path / 'c.yaml'))
    lines = capsys.readouterr().out.splitlines()
    assert lines and all(line.endswith('(0.0000000%)') for line in lines), lines
