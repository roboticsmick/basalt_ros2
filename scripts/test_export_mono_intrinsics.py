"""Tests for export_mono_intrinsics.py.

Run from src/basalt_ros2: python3 -m pytest scripts/test_export_mono_intrinsics.py
"""

import csv
import json
import os
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import export_mono_intrinsics as emi  # noqa: E402
import stills_to_euroc as s2e  # noqa: E402

INTR = {'fx': 1200.0, 'fy': 1201.0, 'cx': 1391.25, 'cy': 1217.75,
        'k1': 0.1, 'k2': -0.02, 'p1': 0.001, 'p2': -0.001,
        'k3': 0.0, 'k4': 0.0, 'k5': 0.0, 'k6': 0.0}

REPORT_HEADER = 'timestamp_ns,cam_id,num_corners,num_projected,used,mean_px,max_px\n'
REPORT_ROWS = ('100,0,100,100,1,0.1,0.3\n'
               '200,0,300,200,1,0.2,0.5\n'
               '300,0,16,0,0,nan,nan\n')


def test_scale_back_matches_the_converter_resize():
    # A bright block's centroid moves from x to (x + 0.5) / s - 0.5 under the
    # converter's area downscale; scale_intrinsics must invert exactly that.
    factor = 4
    img = np.zeros((64, 96), np.uint8)
    img[20:28, 36:52] = 255
    full_centroid = np.array([np.mean([36, 51]), np.mean([20, 27])])
    small = s2e.downscale(img, factor).astype(float)
    ys, xs = np.indices(small.shape)
    small_centroid = np.array([(xs * small).sum(), (ys * small).sum()]) / small.sum()
    back = emi.scale_intrinsics({'fx': 1.0, 'fy': 1.0, 'cx': small_centroid[0], 'cy': small_centroid[1]}, factor)
    assert back['cx'] == pytest.approx(full_centroid[0], abs=1e-9)
    assert back['cy'] == pytest.approx(full_centroid[1], abs=1e-9)


def test_scale_keeps_distortion_and_scales_focal():
    out = emi.scale_intrinsics(INTR, 2)
    assert out['fx'] == 2400.0 and out['fy'] == 2402.0
    assert out['cx'] == pytest.approx((1391.25 + 0.5) * 2 - 0.5)
    assert out['cy'] == pytest.approx((1217.75 + 0.5) * 2 - 0.5)
    for k in ('k1', 'k2', 'p1', 'p2'):
        assert out[k] == INTR[k]
    assert emi.scale_intrinsics(INTR, 1) == INTR


def _fixture(tmp_path: Path, factor: int, n_cams: int = 1, exit_code: int = 0,
             rows: str = REPORT_ROWS, intr: dict | None = None) -> tuple[Path, Path]:
    result, dataset = tmp_path / 'result', tmp_path / 'dataset'
    result.mkdir()
    dataset.mkdir()
    w, h = 5568, 4872
    (dataset / 'dataset_info.json').write_text(json.dumps(
        {'downscale': factor, 'source_size': [w, h], 'size': [w // factor, h // factor]}))
    calib = {'value0': {
        'T_imu_cam': [{'px': 0, 'py': 0, 'pz': 0, 'qx': 0, 'qy': 0, 'qz': 0, 'qw': 1}] * n_cams,
        'intrinsics': [{'camera_type': 'pinhole-radtan8', 'intrinsics': intr or INTR}] * n_cams,
        'resolution': [[w // factor, h // factor]] * n_cams}}
    (result / 'calibration.json').write_text(json.dumps(calib))
    (result / 'run_status.json').write_text(json.dumps(
        {'exit_code': exit_code, 'converged': exit_code == 0,
         'dataset_path': str(dataset.resolve()), 'frames_used': [2] * n_cams}))
    with open(dataset / 'manifest.csv', 'w', newline='') as f:
        csv.writer(f).writerows([['timestamp_ns', 'filename', 'source'],
                                 [100, '100.png', 'G1.JPG'], [200, '200.png', 'G2.JPG'],
                                 [300, '300.png', 'G3.JPG']])
    (result / 'per_image_reprojection.csv').write_text(REPORT_HEADER + rows)
    return result, dataset


def test_export_writes_source_resolution_and_errors(tmp_path):
    result, dataset = _fixture(tmp_path, 2)
    out = tmp_path / 'out'
    s = emi.export(result, dataset, out)
    assert s['fx'] == 2400.0 and s['fy'] == 2402.0
    assert s['cx'] == pytest.approx((1391.25 + 0.5) * 2 - 0.5)
    assert s['cy'] == pytest.approx((1217.75 + 0.5) * 2 - 0.5)
    assert s['image_size'] == [5568, 4872]
    assert s['calibrated_at_downscale'] == 2
    # Weighted by scored corners (num_projected), used frames only, source pixels.
    assert s['mean_reprojection_px'] == pytest.approx(2 * (0.1 * 100 + 0.2 * 200) / 300)
    assert s['max_reprojection_px'] == pytest.approx(1.0)
    assert s['frames_used'] == 2 and s['frames_detected'] == 3 and s['corners_used'] == 300
    assert s['worst_frame'] == 'G2.JPG'
    assert set(s['distortion']) == {'k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6'}
    calib = json.loads((out / 'calibration.json').read_text())['value0']
    assert calib['resolution'][0] == [5568, 4872]
    assert calib['intrinsics'][0]['intrinsics']['fx'] == 2400.0
    with open(out / 'per_image_reprojection.csv') as f:
        rows = list(csv.DictReader(f))
    assert [r['source'] for r in rows] == ['G2.JPG', 'G1.JPG', 'G3.JPG']


def test_nan_row_marked_used_is_skipped_and_sorted_last(tmp_path):
    rows = REPORT_ROWS + '400,0,20,0,1,nan,nan\n'
    result, dataset = _fixture(tmp_path, 1, rows=rows)
    with open(dataset / 'manifest.csv', 'a', newline='') as f:
        csv.writer(f).writerow([400, '400.png', 'G4.JPG'])
    s = emi.export(result, dataset, tmp_path / 'out')
    assert s['frames_used'] == 2
    with open(tmp_path / 'out' / 'per_image_reprojection.csv') as f:
        order = [r['source'] for r in csv.DictReader(f)]
    assert order[:2] == ['G2.JPG', 'G1.JPG']


def test_no_used_frame_refused(tmp_path):
    result, dataset = _fixture(tmp_path, 1, rows='100,0,16,0,0,nan,nan\n')
    with pytest.raises(ValueError, match='no frame was used'):
        emi.export(result, dataset, tmp_path / 'out')
    args = ['--result', str(result), '--dataset', str(dataset), '--output', str(tmp_path / 'o2')]
    assert emi.main(args) == 1


def test_refuses_two_cameras(tmp_path):
    result, dataset = _fixture(tmp_path, 1, n_cams=2)
    with pytest.raises(ValueError, match='one camera'):
        emi.export(result, dataset, tmp_path / 'out')


def test_refuses_resolution_that_does_not_match_the_dataset(tmp_path):
    result, dataset = _fixture(tmp_path, 2)
    info = json.loads((dataset / 'dataset_info.json').read_text())
    info['downscale'] = 4
    (dataset / 'dataset_info.json').write_text(json.dumps(info))
    with pytest.raises(ValueError, match='does not match'):
        emi.export(result, dataset, tmp_path / 'out')


def test_refuses_unconverged_or_missing_status(tmp_path):
    result, dataset = _fixture(tmp_path, 1, exit_code=2)
    with pytest.raises(ValueError, match='did not converge'):
        emi.export(result, dataset, tmp_path / 'out')
    (result / 'run_status.json').unlink()
    with pytest.raises(ValueError, match='missing'):
        emi.export(result, dataset, tmp_path / 'out')


def test_refuses_result_from_another_dataset(tmp_path):
    result, _ = _fixture(tmp_path, 1)
    other = tmp_path / 'other'
    other.mkdir()
    with pytest.raises(ValueError, match='was made from'):
        emi.export(result, other, tmp_path / 'out')


def test_refuses_output_into_an_input_folder(tmp_path):
    result, dataset = _fixture(tmp_path, 1)
    for target in (result, dataset):
        with pytest.raises(ValueError, match='must not be'):
            emi.export(result, dataset, target)
    assert json.loads((result / 'calibration.json').read_text())['value0']['intrinsics'][0]['intrinsics'] == INTR


def test_refuses_non_finite_intrinsics(tmp_path):
    result, dataset = _fixture(tmp_path, 1, intr={**INTR, 'fx': float('nan')})
    with pytest.raises(ValueError, match='non-finite'):
        emi.export(result, dataset, tmp_path / 'out')


def test_main_success_and_missing_file(tmp_path):
    result, dataset = _fixture(tmp_path, 1)
    args = ['--result', str(result), '--dataset', str(dataset), '--output', str(tmp_path / 'out')]
    assert emi.main(args) == 0
    (result / 'per_image_reprojection.csv').unlink()
    assert emi.main(args[:-1] + [str(tmp_path / 'out2')]) == 1
