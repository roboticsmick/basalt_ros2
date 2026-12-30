"""Regression tests for generate_calibration_files.py.

Run from src/basalt_ros2: python3 -m pytest scripts/test_generate_calibration_files.py
"""

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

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


def _full(n_cams: int, n_vign: int) -> dict:
    """A calibration with n_cams cameras on a line 0.1 m apart and every field merge_calibrations reads."""
    calib = _calib(n_cams, n_vign)
    calib['T_imu_cam'] = [{'px': 0.1 * i, 'py': 0.0, 'pz': 0.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0}
                          for i in range(n_cams)]
    for c in calib['intrinsics']:
        c['intrinsics'].update({'fx': 500.0, 'fy': 500.0, 'cx': 320.0, 'cy': 240.0})
    calib['resolution'] = [[640, 480]] * n_cams
    calib.update({'calib_accel_bias': [0.0] * 9, 'calib_gyro_bias': [0.0] * 12, 'imu_update_rate': 200.0,
                  'accel_noise_std': [0.02] * 3, 'gyro_noise_std': [0.0005] * 3, 'accel_bias_std': [0.001] * 3,
                  'gyro_bias_std': [0.0001] * 3, 'cam_time_offset_ns': -2276000})
    return calib


def test_merge_calibrations_gives_each_camera_its_own_vignette(tmp_path: Path) -> None:
    """merge_calibrations.py writes three vignette entries for three cameras, each from its source camera."""
    stereo, three_cam = _full(2, 2), _full(3, 3)
    paths = {}
    for name, calib in (('stereo', stereo), ('three', three_cam)):
        paths[name] = tmp_path / f'{name}.json'
        paths[name].write_text(json.dumps({'value0': calib}))
    out = tmp_path / 'merged.json'
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'merge_calibrations.py')
    subprocess.run([sys.executable, script, '--stereo-imu', str(paths['stereo']), '--three-cam', str(paths['three']),
                    '--output', str(out), '--three-cam-rgb-idx', '2'], check=True, capture_output=True)
    merged = json.loads(out.read_text())['value0']
    assert merged['vignette'] == [stereo['vignette'][0], stereo['vignette'][1], three_cam['vignette'][2]]
    assert merged['T_imu_cam'][2]['px'] == pytest.approx(0.2)


def test_calibration_configs_record_stereo_at_the_odometry_size() -> None:
    """Left and right are recorded for calibration at the size the odometry node receives."""
    config_dir = Path(__file__).resolve().parents[1] / 'config' / 'depthai-ros'

    def stereo_sizes(name: str) -> list:
        params = yaml.safe_load((config_dir / name).read_text())['/oak']['ros__parameters']
        return [(params[cam]['i_width'], params[cam]['i_height']) for cam in ('left', 'right')]

    expected = stereo_sizes('oak_ffc_3p_vio.yaml')
    assert stereo_sizes('oak_ffc_3p_stereo_imu_calibration.yaml') == expected
    assert stereo_sizes('oak_ffc_3p_rgb_stereo_calibration.yaml') == expected


def test_calibration_publisher_refuses_a_calibration_without_image_size(tmp_path: Path) -> None:
    """The publisher stops with an error; it does not assume an image size."""
    package_dir = Path(__file__).resolve().parents[1]
    node = package_dir.parents[1] / 'build' / 'basalt_ros2' / 'calibration_publisher_composable'
    if not node.is_file():
        pytest.skip(f'not built: {node}')
    calib = yaml.safe_load((package_dir / 'config' / 'calibration' / 'calibration.yaml').read_text())
    root = calib.get('value0', calib)
    del root['resolution']
    path = tmp_path / 'calibration.yaml'
    path.write_text(yaml.safe_dump(calib))
    libraries = f"{node.parent}:{os.environ.get('LD_LIBRARY_PATH', '')}"
    run = subprocess.run([str(node), '--ros-args', '-p', f'calib_path:={path}'], capture_output=True, text=True,
                         timeout=20, env={**os.environ, 'LD_LIBRARY_PATH': libraries, 'ROS_LOG_DIR': str(tmp_path)})
    assert 'must contain the image size' in run.stdout + run.stderr
