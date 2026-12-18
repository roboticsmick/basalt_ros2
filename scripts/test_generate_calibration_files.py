"""Regression tests for generate_calibration_files.py.

Run from src/basalt_ros2: python3 -m pytest scripts/test_generate_calibration_files.py
"""

import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import generate_calibration_files as gen  # noqa: E402


def _calib(n_cams: int, n_vign: int) -> dict:
    return {
        'intrinsics': [{'camera_type': 'pinhole-radtan8', 'intrinsics': {'fx': 500.0 + i, 'rpmax': 1.5}}
                       for i in range(n_cams)],
        'vignette': [{'value0': 0, 'value1': 5, 'value2': [[1.0 - 0.1 * i]]} for i in range(n_vign)],
    }


def test_merged_vignette_takes_each_cameras_own_entry() -> None:
    """Each output camera gets the vignette entry of its source camera, by index."""
    stereo, three_cam = _calib(2, 2), _calib(3, 3)
    merged = gen.merged_vignette(stereo, three_cam, si_left=1, si_right=0, tc_rgb=2)
    assert merged == [stereo['vignette'][1], stereo['vignette'][0], three_cam['vignette'][2]]


def test_merged_vignette_is_empty_unless_every_camera_has_one() -> None:
    """An input without one vignette entry per camera gives no vignette, not a shifted one."""
    assert gen.merged_vignette(_calib(2, 0), _calib(3, 3), 0, 1, 2) == []
    assert gen.merged_vignette(_calib(2, 2), _calib(3, 2), 0, 1, 2) == []


def test_yaml_save_keeps_rpmax(tmp_path: Path) -> None:
    """The merged calibration.yaml keeps rpmax, so the node loads the same camera as from the JSON."""
    path = tmp_path / 'calibration.yaml'
    gen.save_calib(_calib(2, 0), str(path))
    loaded = gen.load_calib(str(path))
    assert [c['intrinsics']['rpmax'] for c in loaded['intrinsics']] == [1.5, 1.5]


def test_yaml_load_reads_exponent_only_values_as_floats(tmp_path: Path) -> None:
    """basalt_calibrate writes values such as 1e-08 with no decimal point; they load as floats."""
    path = tmp_path / 'calibration.yaml'
    path.write_text('T_imu_cam: []\nintrinsics: []\ngyro_bias_std: [1e-08, 2E-09, 3.5e-07]\n')
    assert gen.load_calib(str(path))['gyro_bias_std'] == [1e-08, 2e-09, 3.5e-07]
