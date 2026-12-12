"""Regression tests for generate_stereo_camera_info.py.

Run from src/basalt_ros2: python3 -m pytest scripts/test_generate_stereo_camera_info.py
"""

import json
import os
import subprocess
import sys

import pytest
import yaml

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'generate_stereo_camera_info.py')

KB4_CALIB = {
    'T_imu_cam': [
        {'px': 0.0, 'py': 0.0, 'pz': 0.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0},
        {'px': 0.12, 'py': 0.0, 'pz': 0.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0},
    ],
    'intrinsics': [
        {'camera_type': 'kb4', 'intrinsics': {'fx': 450.0, 'fy': 450.0, 'cx': 320.0, 'cy': 200.0,
                                              'k1': 0.35, 'k2': 0.13, 'k3': 0.05, 'k4': 0.02}},
        {'camera_type': 'kb4', 'intrinsics': {'fx': 452.0, 'fy': 451.0, 'cx': 318.0, 'cy': 201.0,
                                              'k1': 0.34, 'k2': 0.14, 'k3': 0.05, 'k4': 0.02}},
    ],
    'resolution': [[640, 400], [640, 400]],
}


def _run(calib_path: str, out_dir: str) -> dict:
    subprocess.run([sys.executable, SCRIPT, '--calib', calib_path, '--output-dir', out_dir],
                   check=True, capture_output=True)
    with open(os.path.join(out_dir, 'down_camera_right.yaml'), encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_yaml_raw_params_matches_json_named_keys(tmp_path: pytest.TempPathFactory) -> None:
    """Basalt YAML stores kb4 as raw_params; it must convert identically to the JSON form."""
    json_path = tmp_path / 'calibration.json'
    json_path.write_text(json.dumps({'value0': KB4_CALIB}))

    raw = json.loads(json.dumps(KB4_CALIB))
    for entry in raw['intrinsics']:
        i = entry['intrinsics']
        entry['intrinsics'] = {'raw_params': [i[k] for k in
                                              ('fx', 'fy', 'cx', 'cy', 'k1', 'k2', 'k3', 'k4')]}
    yaml_path = tmp_path / 'calibration.yaml'
    yaml_path.write_text(yaml.safe_dump(raw))

    from_json = _run(str(json_path), str(tmp_path / 'out_json'))
    from_yaml = _run(str(yaml_path), str(tmp_path / 'out_yaml'))
    assert from_yaml == from_json
    # Right camera P carries the stereo baseline: Tx = -fx_rect * 0.12 m.
    p = from_json['projection_matrix']['data']
    assert p[3] == pytest.approx(-p[0] * 0.12, rel=1e-6)
