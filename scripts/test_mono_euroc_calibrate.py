"""End-to-end tests: basalt_calibrate --no-gui on synthetic EuRoC datasets.

Renders a Kalibr-style AprilGrid seen by a known pinhole camera, runs the real
binary, and checks the recovered intrinsics. Needs a built basalt_calibrate:
set BASALT_CALIBRATE, or build into ros2_ws/build/basalt_ros2/.

Run from src/basalt_ros2: python3 -m pytest scripts/test_mono_euroc_calibrate.py
"""

import contextlib
import csv
import fcntl
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import export_mono_intrinsics as emi  # noqa: E402
import stills_to_euroc as s2e  # noqa: E402

BINARY = Path(os.environ.get(
    'BASALT_CALIBRATE', HERE.parents[2] / 'build' / 'basalt_ros2' / 'basalt_calibrate'))

TAG_COLS, TAG_ROWS = 6, 6
TAG_SIZE, TAG_SPACING = 0.088, 0.3
TAG_PX = 80                                   # 10 cells of 8 texels
PITCH_PX = round(TAG_PX * (1 + TAG_SPACING))  # 104
GAP_PX = PITCH_PX - TAG_PX                    # 24
MARGIN_PX = 60
RES = TAG_SIZE / TAG_PX                       # metres per texel

W, H = 800, 600
K_TRUE = np.array([[600.0, 0, 395.0], [0, 600.0, 305.0], [0, 0, 1]])
BASELINE = np.array([-0.10, 0.0, 0.0])        # cam1 position in cam0 frame
ALL_CORNERS = TAG_COLS * TAG_ROWS * 4


def _tag_image(dictionary, tag_id: int) -> np.ndarray:
    """AprilTag 36h11 with Kalibr's 2-cell black border (OpenCV 4.6 and 4.7+ APIs)."""
    if hasattr(cv2.aruco, 'generateImageMarker'):
        tag = cv2.aruco.generateImageMarker(dictionary, tag_id, TAG_PX, borderBits=2)
    else:
        tag = cv2.aruco.drawMarker(dictionary, tag_id, TAG_PX, borderBits=2)
    # NOTE: OpenCV draws 36h11 rotated 180 degrees from the Kalibr/ethz
    # convention. Both decode the same id, but basalt's corner 0 then lands on
    # the tag's top-right instead of bottom-left (measured 59 px median error).
    return np.rot90(tag, 2)


def _board_texture(perm: list[int] | None = None,
                   shift: dict[int, tuple[int, int]] | None = None) -> np.ndarray:
    """Kalibr AprilGrid: tag id = cols * y + x, y up, black squares at tag corners.

    perm, when given, prints tag perm[i] in grid slot i: the ids still decode
    but the geometry is wrong, so the frame fails pose initialisation.
    shift, when given, prints the tag of a slot (dx, dy) texels off its place,
    so its four corners are detected a few pixels wrong.
    """
    board_px = (TAG_COLS - 1) * PITCH_PX + TAG_PX
    size = board_px + 2 * MARGIN_PX
    tex = np.full((size, size), 255, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    for y in range(TAG_ROWS):
        for x in range(TAG_COLS):
            slot = TAG_COLS * y + x
            tag = _tag_image(dictionary, perm[slot] if perm else slot)
            c0 = MARGIN_PX + x * PITCH_PX
            r0 = MARGIN_PX + board_px - y * PITCH_PX - TAG_PX
            dx, dy = shift.get(slot, (0, 0)) if shift else (0, 0)
            tex[r0 + dy:r0 + dy + TAG_PX, c0 + dx:c0 + dx + TAG_PX] = tag
            for dr in (-GAP_PX, TAG_PX):
                for dc in (-GAP_PX, TAG_PX):
                    tex[r0 + dr:r0 + dr + GAP_PX, c0 + dc:c0 + dc + GAP_PX] = 0
    return tex


def _texel_to_board() -> np.ndarray:
    """Homography from texel (u, v) to board metres (X, Y), pixel centres at integers."""
    board_px = (TAG_COLS - 1) * PITCH_PX + TAG_PX
    u0 = MARGIN_PX - 0.5
    v0 = MARGIN_PX + board_px - 0.5
    return np.array([[RES, 0, -u0 * RES], [0, -RES, v0 * RES], [0, 0, 1]])


def _rot(ax: float, ay: float, az: float) -> np.ndarray:
    rvec = np.array([ax, ay, az], float)
    return cv2.Rodrigues(rvec)[0]


def _poses(n: int) -> list[tuple[np.ndarray, np.ndarray]]:
    """Board-to-cam0 poses: tilted up to ~35 degrees, 0.9 to 1.3 m away."""
    rng = np.random.default_rng(7)
    centre = np.array([0.33, 0.33, 0.0])
    poses = []
    for _ in range(n):
        R = _rot(np.pi + rng.uniform(-0.6, 0.6), rng.uniform(-0.6, 0.6), rng.uniform(-0.4, 0.4))
        t = -R @ centre + np.array([rng.uniform(-0.08, 0.08), rng.uniform(-0.06, 0.06),
                                    rng.uniform(0.9, 1.3)])
        poses.append((R, t))
    return poses


def _corner_pixels(R: np.ndarray, t: np.ndarray, K: np.ndarray = K_TRUE) -> tuple[np.ndarray, np.ndarray]:
    """Every grid corner in the camera frame and in pixels, tag by tag."""
    corners = np.array([[x * TAG_SIZE * (1 + TAG_SPACING) + dx, y * TAG_SIZE * (1 + TAG_SPACING) + dy, 0]
                        for y in range(TAG_ROWS) for x in range(TAG_COLS)
                        for dx, dy in ((0, 0), (TAG_SIZE, 0), (TAG_SIZE, TAG_SIZE), (0, TAG_SIZE))])
    cam = (R @ corners.T).T + t
    px = (K @ cam.T).T
    return cam, px[:, :2] / px[:, 2:]


def _render(tex: np.ndarray, R: np.ndarray, t: np.ndarray,
            K: np.ndarray = K_TRUE, size: tuple[int, int] = (W, H)) -> np.ndarray | None:
    """Render the board, or None if any grid corner falls near the image edge."""
    cam, px = _corner_pixels(R, t, K)
    w, h = size
    if cam[:, 2].min() <= 0.1 or px[:, 0].min() < 30 or px[:, 0].max() > w - 30 \
            or px[:, 1].min() < 30 or px[:, 1].max() > h - 30:
        return None
    homography = K @ np.column_stack([R[:, 0], R[:, 1], t]) @ _texel_to_board()
    return cv2.warpPerspective(tex, homography, (w, h), flags=cv2.INTER_LINEAR,
                               borderMode=cv2.BORDER_CONSTANT, borderValue=128)


def _render_set_with_poses(n: int) -> list[tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
    """Render n frames as (cam0, cam1, R, t); cam1 sits BASELINE from cam0."""
    tex = _board_texture()
    frames = []
    for R, t in _poses(4 * n):
        img0 = _render(tex, R, t)
        img1 = _render(tex, R, t - BASELINE)
        if img0 is not None and img1 is not None:
            frames.append((img0, img1, R, t))
        if len(frames) == n:
            return frames
    raise AssertionError(f'only {len(frames)} of {n} frames fit in the image')


def _render_set(n: int) -> list[tuple[np.ndarray, np.ndarray]]:
    """Render n frames as (cam0, cam1) images; cam1 sits BASELINE from cam0."""
    return [(img0, img1) for img0, img1, _, _ in _render_set_with_poses(n)]


def _true_corners(n: int) -> list[np.ndarray]:
    """Where the grid corners really are in cam0 of each frame of _render_set(n), in pixels."""
    return [_corner_pixels(R, t)[1] for _, _, R, t in _render_set_with_poses(n)]


def _aprilgrid(tmp_path: Path) -> Path:
    path = tmp_path / 'aprilgrid.json'
    path.write_text(json.dumps({'tagCols': TAG_COLS, 'tagRows': TAG_ROWS,
                                'tagSize': TAG_SIZE, 'tagSpacing': TAG_SPACING}))
    return path


def _run(dataset: Path, result: Path, grid: Path, cam_types: list[str],
         extra: tuple[str, ...] = (), prefix: tuple[str, ...] = ()) -> subprocess.CompletedProcess[str]:
    assert BINARY.is_file(), f'build basalt_calibrate first, or set BASALT_CALIBRATE: {BINARY}'
    cmd = [*prefix, str(BINARY), '--no-gui', '--dataset-path', str(dataset), '--dataset-type', 'euroc',
           '--aprilgrid', str(grid), '--result-path', str(result), '--cam-types', *cam_types, *extra]
    return subprocess.run(cmd, capture_output=True, text=True, timeout=600)


def _intrinsics(result: Path) -> list[dict]:
    calib = json.loads((result / 'calibration.json').read_text())['value0']
    return [c['intrinsics'] for c in calib['intrinsics']]


@pytest.fixture(scope='module')
def frames():
    return _render_set(12)


def test_mono_euroc_calibrates_one_camera(tmp_path, frames):
    stills = tmp_path / 'stills'
    stills.mkdir()
    for i, (img0, _) in enumerate(frames):
        cv2.imwrite(str(stills / f'F{i:03d}.png'), img0)
    dataset = tmp_path / 'ds'
    s2e.convert(stills, dataset, 1)

    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'Number of cameras: 1' in proc.stdout

    (intr,) = _intrinsics(tmp_path / 'result')
    assert intr['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)
    assert intr['fy'] == pytest.approx(K_TRUE[1, 1], rel=0.005)
    assert intr['cx'] == pytest.approx(K_TRUE[0, 2], abs=2.0)
    assert intr['cy'] == pytest.approx(K_TRUE[1, 2], abs=2.0)

    with open(tmp_path / 'result' / 'per_image_reprojection.csv') as f:
        rows = list(csv.DictReader(f))
    with open(dataset / 'manifest.csv') as f:
        manifest = [int(r['timestamp_ns']) for r in csv.DictReader(f)]
    assert [int(r['timestamp_ns']) for r in rows] == manifest
    for r in rows:
        assert r['used'] == '1' and r['cam_id'] == '0'
        assert int(r['num_corners']) == ALL_CORNERS
        assert int(r['num_projected']) == ALL_CORNERS
        # A lower bound too, so an all-zero report cannot pass.
        assert 0.005 < float(r['mean_px']) < 0.5
        assert float(r['mean_px']) <= float(r['max_px']) < 2.0
    status = json.loads((tmp_path / 'result' / 'run_status.json').read_text())
    assert status['exit_code'] == 0 and status['frames_used'] == [len(frames)]
    assert Path(status['dataset_path']) == dataset.resolve()


def test_stereo_euroc_still_loads_two_cameras(tmp_path, frames):
    dataset = tmp_path / 'ds'
    for cam in (0, 1):
        data = dataset / 'mav0' / f'cam{cam}' / 'data'
        data.mkdir(parents=True)
        lines = ['#timestamp [ns],filename']
        for i, pair in enumerate(frames):
            t_ns = s2e.FIRST_TIMESTAMP_NS + i * s2e.TIMESTAMP_STEP_NS
            cv2.imwrite(str(data / f'{t_ns}.png'), pair[cam])
            lines.append(f'{t_ns},{t_ns}.png')
        (data.parent / 'data.csv').write_text('\n'.join(lines) + '\n')

    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole', 'pinhole'])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'Number of cameras: 2' in proc.stdout
    for intr in _intrinsics(tmp_path / 'result'):
        assert intr['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)
    with open(tmp_path / 'result' / 'per_image_reprojection.csv') as f:
        assert {r['cam_id'] for r in csv.DictReader(f)} == {'0', '1'}
    calib = json.loads((tmp_path / 'result' / 'calibration.json').read_text())['value0']
    t_c0_c1 = calib['T_imu_cam'][1]
    assert t_c0_c1['px'] == pytest.approx(BASELINE[0], abs=0.002)


def test_cam_type_count_mismatch_fails_cleanly(tmp_path, frames):
    stills = tmp_path / 'stills'
    stills.mkdir()
    for i, (img0, _) in enumerate(frames[:3]):
        cv2.imwrite(str(stills / f'F{i:03d}.png'), img0)
    dataset = tmp_path / 'ds'
    s2e.convert(stills, dataset, 1)
    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole', 'pinhole'])
    assert proc.returncode == 1
    assert '1 camera(s) but 2 --cam-types' in proc.stderr


def _mono_dataset(tmp_path: Path, images: list[np.ndarray], name: str = 'ds', factor: int = 1) -> Path:
    stills = tmp_path / f'{name}_stills'
    stills.mkdir()
    for i, img in enumerate(images):
        cv2.imwrite(str(stills / f'F{i:03d}.png'), img)
    dataset = tmp_path / name
    s2e.convert(stills, dataset, factor)
    return dataset


def _shuffled_frames(n: int) -> list[np.ndarray]:
    """Frames whose tag ids are shuffled on the board: detected, but no valid pose."""
    perm = list(np.random.default_rng(3).permutation(TAG_COLS * TAG_ROWS))
    tex = _board_texture(perm)
    out = []
    for R, t in _poses(4 * n):
        img = _render(tex, R, t)
        if img is not None:
            out.append(img)
        if len(out) == n:
            return out
    raise AssertionError('shuffled frames did not fit')


def test_frame_without_a_pose_is_reported_unused(tmp_path, frames):
    images = [f[0] for f in frames] + _shuffled_frames(1)
    dataset = _mono_dataset(tmp_path, images)
    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    with open(tmp_path / 'result' / 'per_image_reprojection.csv') as f:
        rows = list(csv.DictReader(f))
    assert [r['used'] for r in rows] == ['1'] * len(frames) + ['0']
    assert rows[-1]['mean_px'] == 'nan' and rows[-1]['num_projected'] == '0'
    (intr,) = _intrinsics(tmp_path / 'result')
    assert intr['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)


def test_no_usable_frame_exits_1(tmp_path):
    dataset = _mono_dataset(tmp_path, _shuffled_frames(5))
    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole'])
    assert proc.returncode == 1, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'usable frame' in proc.stderr or 'no initial camera poses' in proc.stderr
    assert not (tmp_path / 'result' / 'calibration.json').exists()


def _warnings(proc: subprocess.CompletedProcess[str]) -> int:
    return proc.stderr.count('may miss tags')


def _no_warning_in_files(result: Path) -> bool:
    return all(b'may miss tags' not in f.read_bytes() for f in result.rglob('*') if f.is_file())


def test_large_images_warn_that_tags_may_be_missed(tmp_path, frames):
    """Regression: 5568 x 4872 stills lost a quarter of their corners with no message."""
    grid = _aprilgrid(tmp_path)
    tall = np.full((8008, 16), 128, np.uint8)
    large = _run(_mono_dataset(tmp_path, [tall, tall], 'large'), tmp_path / 'large_result', grid, ['pinhole'])
    assert large.returncode == 1, large.stdout[-3000:] + large.stderr[-3000:]
    assert _warnings(large) == 1 and '16 x 8008' in large.stderr and '--downscale 3' in large.stderr
    assert 'may miss tags' not in large.stdout and _no_warning_in_files(tmp_path / 'large_result')

    # The cache from the run above is reused, so detection and the warning are skipped.
    cached = _run(tmp_path / 'large', tmp_path / 'large_result', grid, ['pinhole'])
    assert 'Loaded detected corners' in cached.stdout and _warnings(cached) == 0

    at_limit = np.full((16, 4000), 128, np.uint8)
    limit = _run(_mono_dataset(tmp_path, [at_limit, at_limit], 'limit'), tmp_path / 'limit_result', grid, ['pinhole'])
    assert limit.returncode == 1 and 'Detecting corners' in limit.stdout
    assert _warnings(limit) == 0

    small = _run(_mono_dataset(tmp_path, [img0 for img0, _ in frames], 'small'), tmp_path / 'small_result', grid, ['pinhole'])
    assert small.returncode == 0 and _warnings(small) == 0


def test_large_second_camera_warns_once(tmp_path):
    """The size is checked on every camera, not only cam0 of the first frame."""
    dataset = tmp_path / 'ds'
    images = (np.full((16, 16), 128, np.uint8), np.full((16, 4008), 128, np.uint8))
    for cam, img in enumerate(images):
        data = dataset / 'mav0' / f'cam{cam}' / 'data'
        data.mkdir(parents=True)
        lines = ['#timestamp [ns],filename']
        for i in range(3):
            t_ns = s2e.FIRST_TIMESTAMP_NS + i * s2e.TIMESTAMP_STEP_NS
            cv2.imwrite(str(data / f'{t_ns}.png'), img)
            lines.append(f'{t_ns},{t_ns}.png')
        (data.parent / 'data.csv').write_text('\n'.join(lines) + '\n')
    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole', 'pinhole'])
    assert 'Detecting corners' in proc.stdout
    assert _warnings(proc) == 1 and '4008 x 16' in proc.stderr


def test_stale_cache_from_another_dataset_refused(tmp_path, frames):
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    first = _mono_dataset(tmp_path, [f[0] for f in frames], 'first')
    assert _run(first, result, grid, ['pinhole']).returncode == 0
    saved = _result_files(result)
    second = _mono_dataset(tmp_path, [f[1] for f in frames], 'second')
    proc = _run(second, result, grid, ['pinhole'])
    assert proc.returncode == 1
    assert 'another dataset' in proc.stderr
    # The refused run used to delete the result of the first one.
    assert _result_files(result) == saved and 'run_status.json' in saved
    assert 'are from an earlier run and were kept' in proc.stderr


def test_corner_cache_reused_with_its_stamp(tmp_path, frames):
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    assert _run(dataset, tmp_path / 'a', grid, ['pinhole']).returncode == 0
    (tmp_path / 'b').mkdir()
    for name in ('calib-cam_detected_corners.cereal', 'calib-cam_dataset_stamp.txt'):
        shutil.copy(tmp_path / 'a' / name, tmp_path / 'b' / name)
    proc = _run(dataset, tmp_path / 'b', grid, ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'Loaded detected corners' in proc.stdout
    assert 'Started detecting corners' not in proc.stdout


def test_unknown_camera_model_refused(tmp_path, frames):
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames[:4]])
    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['fov'])
    assert proc.returncode == 1
    assert "unknown camera model 'fov'" in proc.stderr


def test_single_frame_refused(tmp_path, frames):
    dataset = _mono_dataset(tmp_path, [frames[0][0]])
    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole'])
    assert proc.returncode == 1
    assert 'at least 2 are needed' in proc.stderr


def test_gap_in_camera_numbering_counts_cam0_only(tmp_path, frames):
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames[:4]])
    shutil.copytree(dataset / 'mav0' / 'cam0', dataset / 'mav0' / 'cam2')
    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole', 'pinhole'])
    assert proc.returncode == 1
    assert '1 camera(s) but 2 --cam-types' in proc.stderr
    assert 'numbered without gaps' in proc.stderr


def test_downscaled_dataset_exports_source_intrinsics(tmp_path):
    # Render at twice the resolution with a camera whose centre is off-centre
    # by a fraction of a pixel, calibrate at half size, export, compare.
    k_full = np.array([[1200.0, 0, 790.3], [0, 1200.0, 610.7], [0, 0, 1]])
    size = (2 * W, 2 * H)
    tex = _board_texture()
    images = []
    for R, t in _poses(48):
        img = _render(tex, R, t, k_full, size)
        if img is not None:
            images.append(img)
        if len(images) == 12:
            break
    dataset = _mono_dataset(tmp_path, images, factor=2)
    result = tmp_path / 'result'
    proc = _run(dataset, result, _aprilgrid(tmp_path), ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    s = emi.export(result, dataset, tmp_path / 'export')
    assert s['image_size'] == list(size)
    assert s['fx'] == pytest.approx(k_full[0, 0], rel=0.005)
    assert s['fy'] == pytest.approx(k_full[1, 1], rel=0.005)
    assert s['cx'] == pytest.approx(k_full[0, 2], abs=1.5)
    assert s['cy'] == pytest.approx(k_full[1, 2], abs=1.5)


def test_holdout_frames_are_scored_but_not_solved(tmp_path, frames):
    images = [f[0] for f in frames]
    held = [i for i in range(len(images)) if i % 4 == 3]
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path / 'a', images)
    proc = _run(dataset, tmp_path / 'a' / 'result', grid, ['pinhole'], ('--holdout-every', '4'))
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]

    with open(tmp_path / 'a' / 'result' / 'per_image_reprojection.csv') as f:
        rows = list(csv.DictReader(f))
    assert [i for i, r in enumerate(rows) if r['holdout'] == '1'] == held
    for i, r in enumerate(rows):
        assert r['used'] == ('0' if i in held else '1')
        # Held-out frames still get a fitted pose and a real error.
        assert int(r['num_projected']) == ALL_CORNERS
        assert 0.005 < float(r['mean_px']) < 0.5

    status = json.loads((tmp_path / 'a' / 'result' / 'run_status.json').read_text())
    assert status['frames_used'] == [len(images) - len(held)]
    assert status['frames_usable'] == status['frames_used'], status   # held-out frames are not usable frames
    assert status['holdout_every'] == 4 and status['holdout_converged'] is True
    assert status['holdout_frames'] == status['holdout_frames_fitted'] == len(held), status
    assert status['stop_rule'] in ('increment', 'relative_cost') and 0 <= status['stop_lambda'] < 1, status
    assert status['holdout']['corners'] == len(held) * ALL_CORNERS
    assert status['train']['corners'] == (len(images) - len(held)) * ALL_CORNERS
    for part in ('train', 'holdout'):
        st = status[part]
        assert 0.005 < st['median_px'] <= st['p90_px'] < 0.5
        assert st['mean_px'] <= st['rms_px'] < 0.5

    # The saved intrinsics must equal a solve on a dataset without the
    # held-out frames, so the held-out frames cannot have leaked in.
    kept = [img for i, img in enumerate(images) if i not in held]
    dataset_b = _mono_dataset(tmp_path / 'b', kept)
    proc = _run(dataset_b, tmp_path / 'b' / 'result', grid, ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    (a,) = _intrinsics(tmp_path / 'a' / 'result')
    (b,) = _intrinsics(tmp_path / 'b' / 'result')
    for key in ('fx', 'fy', 'cx', 'cy'):
        assert a[key] == pytest.approx(b[key], rel=1e-5)


def test_no_holdout_reports_zero_holdout_rows(tmp_path, frames):
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames[:6]])
    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    with open(tmp_path / 'result' / 'per_image_reprojection.csv') as f:
        rows = list(csv.DictReader(f))
    assert [r['holdout'] for r in rows] == ['0'] * 6
    status = json.loads((tmp_path / 'result' / 'run_status.json').read_text())
    assert 'holdout' not in status and status['train']['corners'] == 6 * ALL_CORNERS


def test_holdout_every_one_refused(tmp_path, frames):
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames[:4]])
    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole'], ('--holdout-every', '1'))
    assert proc.returncode == 1
    assert '--holdout-every must be 0 or at least 2' in proc.stderr


# More frames than two reduce leaves (REDUCE_GRAIN is 16 in poses_optimize.h),
# so the parallel sums really split and join.
REPEAT_FRAMES = 36


@pytest.fixture(scope='module')
def many_frames():
    return _render_set(REPEAT_FRAMES)


def _stereo_dataset(tmp_path: Path, pairs: list[tuple[np.ndarray, np.ndarray]]) -> Path:
    dataset = tmp_path / 'ds'
    for cam in (0, 1):
        data = dataset / 'mav0' / f'cam{cam}' / 'data'
        data.mkdir(parents=True)
        lines = ['#timestamp [ns],filename']
        for i, pair in enumerate(pairs):
            t_ns = s2e.FIRST_TIMESTAMP_NS + i * s2e.TIMESTAMP_STEP_NS
            cv2.imwrite(str(data / f'{t_ns}.png'), pair[cam])
            lines.append(f'{t_ns},{t_ns}.png')
        (data.parent / 'data.csv').write_text('\n'.join(lines) + '\n')
    return dataset


@pytest.mark.parametrize('cam_types', [['pinhole'], ['pinhole-radtan8'], ['pinhole', 'pinhole']],
                         ids=['pinhole', 'radtan8', 'stereo'])
def test_repeat_runs_give_byte_identical_calibration(tmp_path: Path, many_frames, cam_types: list[str]) -> None:
    """Same dataset, fresh result folders, different core counts: same bytes.

    Regression for H-G1: an unseeded pose RANSAC and a thread-order-dependent
    cost sum made every run land on slightly different numbers.
    """
    if shutil.which('taskset') is None or len(os.sched_getaffinity(0)) < 4:
        pytest.skip('taskset and 4 usable CPUs are needed to vary the core count')
    grid = _aprilgrid(tmp_path)
    if len(cam_types) == 2:
        dataset = _stereo_dataset(tmp_path, many_frames)
    else:
        dataset = _mono_dataset(tmp_path, [f[0] for f in many_frames])
    outputs = []
    for name, cores in (('one', '0'), ('four', '0-3'), ('four_again', '0-3')):
        proc = _run(dataset, tmp_path / name, grid, cam_types, prefix=('taskset', '-c', cores))
        assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
        assert '[CONVERGED] ' in proc.stdout
        status = json.loads((tmp_path / name / 'run_status.json').read_text())
        # Guard: under 2 leaves the reduce never joins and this test proves nothing.
        assert all(n > 32 for n in status['frames_used']), status['frames_used']
        outputs.append(((tmp_path / name / 'calibration.json').read_bytes(),
                        (tmp_path / name / 'per_image_reprojection.csv').read_bytes()))
    assert len(outputs[0][0]) > 100
    assert outputs[0] == outputs[1], 'one core and four cores disagree'
    assert outputs[1] == outputs[2], 'two four-core runs disagree'


def _swap_in_foreign_cache(tmp_path: Path, dataset: Path, grid: Path, foreign: Path) -> Path:
    """Result folder whose stamp matches dataset but whose corner cache is foreign's."""
    result = tmp_path / 'victim'
    assert _run(dataset, result, grid, ['pinhole']).returncode == 0
    for name in ('calibration.json', 'calib-cam_init_poses.cereal', 'run_status.json',
                 'per_image_reprojection.csv'):
        (result / name).unlink(missing_ok=True)
    shutil.copy(foreign / 'calib-cam_detected_corners.cereal', result / 'calib-cam_detected_corners.cereal')
    return result


def test_cache_with_frames_outside_the_dataset_is_filtered(tmp_path: Path, frames) -> None:
    """Regression for H-G1e: cached corners for a timestamp the dataset lacks
    reached the solver with no pose and terminated the program."""
    grid = _aprilgrid(tmp_path)
    big = _mono_dataset(tmp_path, [f[0] for f in frames], 'big')
    assert _run(big, tmp_path / 'big_result', grid, ['pinhole']).returncode == 0
    small = _mono_dataset(tmp_path, [f[0] for f in frames[:6]], 'small')
    result = _swap_in_foreign_cache(tmp_path, small, grid, tmp_path / 'big_result')

    proc = _run(small, result, grid, ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'Loaded detected corners' in proc.stdout
    assert 'ignored 6 cached corner set(s)' in proc.stderr
    (intr,) = _intrinsics(result)
    assert intr['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)
    status = json.loads((result / 'run_status.json').read_text())
    assert status['frames_used'] == [6]


def test_cache_with_an_extra_camera_is_filtered(tmp_path: Path, frames) -> None:
    """Regression for H-G1e: cached corners for a camera the run does not have
    indexed past the end of the intrinsics."""
    grid = _aprilgrid(tmp_path)
    stereo = _stereo_dataset(tmp_path, frames)
    assert _run(stereo, tmp_path / 'stereo_result', grid, ['pinhole', 'pinhole']).returncode == 0
    mono = _mono_dataset(tmp_path, [f[0] for f in frames], 'mono')
    result = _swap_in_foreign_cache(tmp_path, mono, grid, tmp_path / 'stereo_result')

    proc = _run(mono, result, grid, ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert f'ignored {len(frames)} cached corner set(s)' in proc.stderr
    (intr,) = _intrinsics(result)
    assert intr['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)


def test_calibration_guards_selftest() -> None:
    """Regression for H-G1c and H-G1d: non-finite corners must not abort the
    pose initialisation, and a NaN cost must not be accepted by the solver."""
    selftest = BINARY.with_name('basalt_calib_guards_selftest')
    if not selftest.is_file():
        pytest.skip(f'basalt_calib_guards_selftest is not built next to {BINARY}')
    proc = subprocess.run([str(selftest)], capture_output=True, text=True, timeout=120)
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'PASS ransac_survives_non_finite_corners' in proc.stdout
    assert 'PASS solver_rejects_nan_cost' in proc.stdout
    assert 'PASS step_decision_rejects_non_finite' in proc.stdout
    assert 'PASS cost_drop_decision' in proc.stdout
    assert 'PASS fixed_intrinsics_stay_fixed' in proc.stdout
    assert 'PASS four_term_solve_finds_four_terms' in proc.stdout
    assert 'PASS mask_zeroes_only_fixed_blocks' in proc.stdout
    assert 'PASS mask_follows_the_model' in proc.stdout
    assert 'PASS measurements_can_be_replaced' in proc.stdout
    assert 'PASS reject_rule_selects_corners' in proc.stdout
    assert 'PASS reject_rule_drops_frames' in proc.stdout
    assert 'PASS reject_passes_stop_rule' in proc.stdout
    assert 'PASS exit_codes_rank_failure_first' in proc.stdout
    assert 'PASS spline_knots_follow_poses' in proc.stdout
    assert 'PASS spline_knots_across_poses' in proc.stdout
    assert 'PASS spline_relative_cost_stop' in proc.stdout
    assert 'PASS large_image_rule' in proc.stdout
    assert 'PASS replaced_files_are_whole_or_old' in proc.stdout
    assert 'PASS calibration_files_are_saved_together' in proc.stdout
    assert 'PASS usable_calibration_rule' in proc.stdout
    assert 'PASS foreign_cache_entries_are_dropped' in proc.stdout
    assert 'PASS rotation_needs_three_axes' in proc.stdout
    assert 'PASS imu_rate_survives_wrong_stamps' in proc.stdout
    assert 'PASS spline_rejects_nan_cost' in proc.stdout
    assert 'PASS knot_count_at_the_limit' in proc.stdout
    assert 'PASS spline_needs_a_corner' in proc.stdout
    assert 'PASS recorded_pose_rule' in proc.stdout


def test_holdout_and_cache_reuse_repeat_byte_identical(tmp_path: Path, many_frames) -> None:
    """A fresh 1-core run and a 4-core run from its corner cache, both with
    held-out frames, must agree on every output file (H-G1f)."""
    if shutil.which('taskset') is None or len(os.sched_getaffinity(0)) < 4:
        pytest.skip('taskset and 4 usable CPUs are needed to vary the core count')
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in many_frames])
    extra = ('--holdout-every', '5')
    proc = _run(dataset, tmp_path / 'fresh', grid, ['pinhole'], extra, prefix=('taskset', '-c', '0'))
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    (tmp_path / 'cached').mkdir()
    for name in ('calib-cam_detected_corners.cereal', 'calib-cam_dataset_stamp.txt'):
        shutil.copy(tmp_path / 'fresh' / name, tmp_path / 'cached' / name)
    proc = _run(dataset, tmp_path / 'cached', grid, ['pinhole'], extra, prefix=('taskset', '-c', '0-3'))
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'Loaded detected corners' in proc.stdout
    assert 'Inlier refit kept for' in proc.stdout
    for name in ('calibration.json', 'per_image_reprojection.csv', 'run_status.json'):
        assert (tmp_path / 'fresh' / name).read_bytes() == (tmp_path / 'cached' / name).read_bytes(), name
    status = json.loads((tmp_path / 'cached' / 'run_status.json').read_text())
    assert status['holdout']['corners'] > 0


def _pairs_with_a_wider_held_out_rig(n: int, every: int) -> list[tuple[np.ndarray, np.ndarray]]:
    """_render_set(n), but in every held-out pair cam1 sits 15 % further out, so the held-out pairs do not fit the saved rig."""
    tex = _board_texture()
    pairs = []
    for i, (img0, img1, R, t) in enumerate(_render_set_with_poses(n)):
        if i % every == every - 1:
            img1 = _render(tex, R, t - 1.15 * BASELINE)
            assert img1 is not None
        pairs.append((img0, img1))
    return pairs


def test_holdout_fit_does_not_change_the_training_errors_of_two_cameras(tmp_path: Path) -> None:
    """Regression: with two cameras the held-out fit moved the transform between them and the training poses,
    and the report gave the training frames the error of that refitted model (1.0 px for a 0.11 px result).
    The held-out error itself read low for the same reason: the fit must hold the transform fixed."""
    pairs = _pairs_with_a_wider_held_out_rig(12, 4)
    kept = [pair for i, pair in enumerate(pairs) if i % 4 != 3]
    grid = _aprilgrid(tmp_path)
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    runs = {}
    for name, used, extra in (('a', pairs, ('--holdout-every', '4')), ('b', kept, ())):
        proc = _run(_stereo_dataset(tmp_path / name, used), tmp_path / name / 'result', grid, ['pinhole', 'pinhole'], extra)
        assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
        with open(tmp_path / name / 'result' / 'per_image_reprojection.csv') as f:
            rows = [r for r in csv.DictReader(f) if r['holdout'] == '0']
        status = json.loads((tmp_path / name / 'result' / 'run_status.json').read_text())
        runs[name] = (status, rows)
    (with_fit, rows_a), (without, rows_b) = runs['a'], runs['b']
    # Guard: the held-out pairs must not fit the saved rig, or this test proves nothing.
    # WHY: with the rig held fixed the wider held-out cam1 costs about 4.1 px; a fit that refits the baseline
    # reads about 2.9 px.
    assert with_fit['holdout']['mean_px'] > 3.5
    # The same training frames solved without any held-out fit give the same errors, frame by frame.
    # The two solves visit their frames in another order, so the last printed digit may differ.
    assert with_fit['train']['corners'] == without['train']['corners']
    for key in ('mean_px', 'rms_px', 'median_px', 'p90_px'):
        assert with_fit['train'][key] == pytest.approx(without['train'][key], abs=2e-6), key
    assert len(rows_a) == len(rows_b) == 2 * len(kept)
    for a, b in zip(rows_a, rows_b, strict=True):
        assert [a[k] for k in ('cam_id', 'num_projected', 'used')] == [b[k] for k in ('cam_id', 'num_projected', 'used')]
        for key in ('mean_px', 'max_px'):
            assert float(a[key]) == pytest.approx(float(b[key]), abs=2e-6), (a, b)


def test_radtan8_terms_presets(tmp_path: Path, frames) -> None:
    """H-G2: --radtan8-terms 8 gives the same bytes as no option, and 4 holds
    k3 to k6 at exactly zero while k1, k2, p1, p2 are still estimated.

    Identity with results from before the option existed is checked on the
    GoPro set by hand, not here."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    cam = ['pinhole-radtan8']
    outputs = {}
    for name, extra in (('default', ()), ('eight', ('--radtan8-terms', '8')), ('four', ('--radtan8-terms', '4'))):
        proc = _run(dataset, tmp_path / name, grid, cam, extra)
        assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
        outputs[name] = [(tmp_path / name / f).read_bytes()
                         for f in ('calibration.json', 'per_image_reprojection.csv', 'run_status.json')]
    assert outputs['default'] == outputs['eight']
    assert outputs['default'][0] != outputs['four'][0]
    (full,) = _intrinsics(tmp_path / 'default')
    (four,) = _intrinsics(tmp_path / 'four')
    assert any(full[k] != 0.0 for k in ('k3', 'k4', 'k5', 'k6')), full
    assert all(four[k] == 0.0 for k in ('k3', 'k4', 'k5', 'k6')), four
    assert all(four[k] != 0.0 for k in ('k1', 'k2', 'p1', 'p2')), four
    assert four['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)
    assert json.loads((tmp_path / 'four' / 'run_status.json').read_text())['radtan8_terms'] == 4
    default = json.loads((tmp_path / 'default' / 'run_status.json').read_text())
    assert 'radtan8_terms' not in default and 'radtan8_two_stage' not in default


def test_radtan8_terms_refused_for_another_model(tmp_path: Path, frames) -> None:
    """H-G2: the four-term preset on a model without k3 to k6 must fail, not
    fix four unrelated parameters."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    proc = _run(dataset, tmp_path / 'out', grid, ['kb4'], ('--radtan8-terms', '4'))
    assert proc.returncode == 1, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert '--radtan8-terms 4 needs pinhole-radtan8' in proc.stderr
    assert not (tmp_path / 'out' / 'calibration.json').exists()


@pytest.mark.parametrize('terms', ['3', '5'])
def test_radtan8_terms_other_values_refused(tmp_path: Path, frames, terms: str) -> None:
    """H-G2: only 8 and 4 are presets; anything else must fail at the command line."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    proc = _run(dataset, tmp_path / 'out', grid, ['pinhole-radtan8'], ('--radtan8-terms', terms))
    # 105 is CLI11's validation error; an abort further in would also be non-zero.
    assert proc.returncode == 105, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert '--radtan8-terms' in proc.stderr
    assert not (tmp_path / 'out' / 'calibration.json').exists()


def test_radtan8_four_terms_with_holdout(tmp_path: Path, frames) -> None:
    """H-G2: the four-term preset and held-out scoring work together."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    proc = _run(dataset, tmp_path / 'out', grid, ['pinhole-radtan8'], ('--radtan8-terms', '4', '--holdout-every', '4'))
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    status = json.loads((tmp_path / 'out' / 'run_status.json').read_text())
    assert status['radtan8_terms'] == 4
    assert status['holdout']['corners'] > 0
    (intr,) = _intrinsics(tmp_path / 'out')
    assert all(intr[k] == 0.0 for k in ('k3', 'k4', 'k5', 'k6')), intr



FISHEYE_SIZE = (640, 480)
WIDE_PX = 3000                                # side of the pinhole picture the fisheye one is cut from
K_WIDE = np.array([[600.0, 0, WIDE_PX / 2], [0, 600.0, WIDE_PX / 2], [0, 0, 1]])


def _fisheye_frames(n: int, focal: float, seed: int) -> list[np.ndarray]:
    """The board through an equidistant fisheye lens (radius = focal * angle), spread over the whole image."""
    w, h = FISHEYE_SIZE
    u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    x, y = (u - w / 2) / focal, (v - h / 2) / focal
    angle = np.hypot(x, y)
    stretch = np.where(angle > 1e-9, np.tan(np.minimum(angle, 1.45)) / np.maximum(angle, 1e-9), 1.0)
    map_x = (K_WIDE[0, 0] * x * stretch + K_WIDE[0, 2]).astype(np.float32)
    map_y = (K_WIDE[1, 1] * y * stretch + K_WIDE[1, 2]).astype(np.float32)
    rng = np.random.default_rng(seed)
    tex = _board_texture()
    centre = np.array([0.33, 0.33, 0.0])
    frames: list[np.ndarray] = []
    for _ in range(20 * n):
        R = _rot(np.pi + rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), rng.uniform(-0.4, 0.4))
        depth = rng.uniform(0.55, 0.9)
        t = -R @ centre + np.array([rng.uniform(-0.9, 0.9) * depth, rng.uniform(-0.9, 0.9) * depth * 0.75, depth])
        cam, _ = _corner_pixels(R, t, K_WIDE)
        off_axis = np.arctan2(np.hypot(cam[:, 0], cam[:, 1]), cam[:, 2])
        around = np.arctan2(cam[:, 1], cam[:, 0])
        px_u, px_v = w / 2 + focal * off_axis * np.cos(around), h / 2 + focal * off_axis * np.sin(around)
        if cam[:, 2].min() < 0.1 or off_axis.max() > 1.3 or px_u.min() < 15 or px_u.max() > w - 15 \
                or px_v.min() < 15 or px_v.max() > h - 15:
            continue
        homography = K_WIDE @ np.column_stack([R[:, 0], R[:, 1], t]) @ _texel_to_board()
        wide = cv2.warpPerspective(tex, homography, (WIDE_PX, WIDE_PX), flags=cv2.INTER_LINEAR,
                                   borderMode=cv2.BORDER_CONSTANT, borderValue=128)
        frames.append(cv2.remap(wide, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=128))
        if len(frames) == n:
            return frames
    raise AssertionError(f'only {len(frames)} of {n} frames fit in the image')


@pytest.mark.parametrize('focal, seed, codes, outcome, worst_px',
                         [(330.0, 4, (0,), 'kept', 0.2), (270.0, 2, (0, 2), 'kept', 0.5), (366.0, 2, (2,), 'not_kept', 0.5)],
                         ids=['rescued', 'lower_cost', 'first_kept'])
def test_radtan8_eight_terms_solved_in_two_stages_when_the_first_solve_stalls(
        tmp_path: Path, focal: float, seed: int, codes: tuple[int, ...], outcome: str, worst_px: float) -> None:
    """An eight-term solve that does not converge is tried again with k3 to k6 held, then free.

    The first solve stalls at 0.30 px on the first set and at 0.78 px on the second, where the retry ends lower
    and may or may not converge, so that set fixes neither the exit code nor the bytes. On the third the retry ends on a higher cost (4.1 px), so the first result
    has to come back. Four terms never retry, and run_all retries as --no-gui does.
    """
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, _fisheye_frames(30, focal, seed))
    proc = _run(dataset, tmp_path / 'out', grid, ['pinhole-radtan8'])
    assert proc.returncode in codes, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'Eight-term solve did not converge' in proc.stdout
    status = json.loads((tmp_path / 'out' / 'run_status.json').read_text())
    assert status['radtan8_two_stage'] == outcome and status['converged'] is (proc.returncode == 0), status
    assert status['train']['mean_px'] < worst_px, status
    gui = _run_gui(dataset, tmp_path / 'gui', grid, ['pinhole-radtan8'], ('run_all',))
    assert gui.returncode in codes, gui.stdout[-2000:] + gui.stderr[-2000:]
    if len(codes) == 1:
        assert (tmp_path / 'gui' / 'calibration.json').read_bytes() == (tmp_path / 'out' / 'calibration.json').read_bytes()
    four = _run(dataset, tmp_path / 'four', grid, ['pinhole-radtan8'], ('--radtan8-terms', '4'))
    assert four.returncode in (0, 2), four.stderr[-2000:]
    assert 'Eight-term solve' not in four.stdout
    assert 'radtan8_two_stage' not in json.loads((tmp_path / 'four' / 'run_status.json').read_text())


def _shifted_frame(slots: dict[int, tuple[int, int]], pose_index: int) -> np.ndarray:
    """One frame of a board whose listed tags are printed off their place."""
    tex = _board_texture(shift=slots)
    usable = [img for img in (_render(tex, R, t) for R, t in _poses(80)) if img is not None]
    return usable[pose_index]


REJECT_FILES = ('calibration.json', 'per_image_reprojection.csv', 'run_status.json')


def test_reject_px_without_outliers_changes_nothing(tmp_path: Path, frames) -> None:
    """H-G3: when no corner is over the threshold there is no refit and the output is the same."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    off = _run(dataset, tmp_path / 'off', grid, ['pinhole'])
    on = _run(dataset, tmp_path / 'on', grid, ['pinhole'], ('--reject-px', '20'))
    assert off.returncode == 0 and on.returncode == 0, on.stdout[-3000:] + on.stderr[-3000:]
    assert 'Rejection stable after 0 refit(s)' in on.stdout
    assert 'Rejection' not in off.stdout
    assert (tmp_path / 'on' / 'calibration.json').read_bytes() == (tmp_path / 'off' / 'calibration.json').read_bytes()
    # The report differs only by the rejection columns and the reject block.
    off_csv, on_csv = ((tmp_path / d / 'per_image_reprojection.csv').read_text().splitlines() for d in ('off', 'on'))
    assert off_csv[0].endswith(',holdout')
    assert on_csv[0] == off_csv[0] + ',num_rejected,frame_dropped'
    assert on_csv[1:] == [line + ',0,0' for line in off_csv[1:]]
    off_status, on_status = (json.loads((tmp_path / d / 'run_status.json').read_text()) for d in ('off', 'on'))
    assert 'reject' not in off_status
    assert on_status.pop('reject') == {'px_at_800': 20, 'refits': 0, 'stable': True,
                                       'corners_rejected': 0, 'frames_dropped': 0}
    assert on_status == off_status


def test_reject_px_removes_outliers_and_repeats(tmp_path: Path, frames) -> None:
    """H-G3: shifted tags are rejected, a frame that loses most corners is dropped, and runs repeat."""
    # Shifts along one axis only: a diagonal shift runs the tag into a black corner square.
    moves = ((6, 0), (-6, 0), (0, 6), (0, -6))
    few = {7: moves[0], 20: moves[3], 28: moves[1]}
    rng = np.random.default_rng(11)
    many = {slot: moves[int(rng.integers(4))] for slot in range(TAG_COLS * TAG_ROWS)}
    images = [f[0] for f in frames] + [_shifted_frame(few, 20), _shifted_frame(many, 21)]
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, images)

    # The reference is the solve on the clean frames alone, not K_TRUE: rendering and
    # detection give the clean solve its own small offset from the true values.
    clean = _run(_mono_dataset(tmp_path, [f[0] for f in frames], name='clean_ds'), tmp_path / 'clean', grid, ['pinhole'])
    assert clean.returncode == 0, clean.stdout[-3000:] + clean.stderr[-3000:]
    off = _run(dataset, tmp_path / 'off', grid, ['pinhole'])
    runs = {name: _run(dataset, tmp_path / name, grid, ['pinhole'], ('--reject-px', '2.0'),
                       prefix=('taskset', '-c', cores))
            for name, cores in (('on_1c', '0'), ('on_4c', '0-3'))}
    assert off.returncode == 0, off.stdout[-3000:] + off.stderr[-3000:]
    for name, proc in runs.items():
        assert proc.returncode == 0, name + proc.stdout[-3000:] + proc.stderr[-3000:]
        assert 'Rejection stable' in proc.stdout
        passes = [line for line in proc.stdout.splitlines() if line.startswith('Reject pass')]
        assert passes and passes[-1].endswith(' 1 frames dropped'), passes
    for name in REJECT_FILES:
        assert (tmp_path / 'on_1c' / name).read_bytes() == (tmp_path / 'on_4c' / name).read_bytes(), name

    with open(tmp_path / 'on_4c' / 'per_image_reprojection.csv') as f:
        rows = list(csv.DictReader(f))
    assert [r['used'] for r in rows] == ['1'] * (len(frames) + 1) + ['0']
    assert [r['frame_dropped'] for r in rows] == ['0'] * (len(frames) + 1) + ['1']
    few_row, dropped_row = rows[-2], rows[-1]
    assert int(few_row['num_rejected']) >= 1, few_row
    assert int(few_row['num_projected']) == int(few_row['num_corners']) - int(few_row['num_rejected'])
    assert int(dropped_row['num_rejected']) > int(dropped_row['num_corners']) // 2, dropped_row
    assert dropped_row['num_projected'] == '0' and dropped_row['mean_px'] == 'nan'
    status = json.loads((tmp_path / 'on_4c' / 'run_status.json').read_text())
    assert status['frames_used'] == [len(frames) + 1]
    assert status['reject']['frames_dropped'] == 1 and status['reject']['stable'] is True
    kept = [r for r in rows if r['used'] == '1']
    assert status['reject']['corners_rejected'] == sum(int(r['num_rejected']) for r in kept)
    assert status['train']['corners'] == sum(int(r['num_projected']) for r in kept)
    assert float(few_row['max_px']) <= 2.0 * H / 800.0
    fx_clean, fx_off, fx_on = (_intrinsics(tmp_path / d)[0]['fx'] for d in ('clean', 'off', 'on_4c'))
    assert abs(fx_on - fx_clean) < 0.5 * abs(fx_off - fx_clean), (fx_clean, fx_off, fx_on)


def _outlier_frames() -> tuple[np.ndarray, np.ndarray]:
    """A frame with three shifted tags and a frame with every tag shifted."""
    moves = ((6, 0), (-6, 0), (0, 6), (0, -6))
    rng = np.random.default_rng(11)
    many = {slot: moves[int(rng.integers(4))] for slot in range(TAG_COLS * TAG_ROWS)}
    return _shifted_frame({7: moves[0], 20: moves[3], 28: moves[1]}, 20), _shifted_frame(many, 21)


@pytest.mark.parametrize('value', ['nan', '-nan', '-1', '1e-7', '1000.5', 'abc'])
def test_reject_px_bad_values_refused(tmp_path: Path, frames, value: str) -> None:
    """H-G3h1: NaN passed the range check and aborted; every bad value must be refused cleanly."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    proc = _run(dataset, tmp_path / 'out', grid, ['pinhole'], ('--reject-px', value))
    assert proc.returncode > 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert '--reject-px' in proc.stderr
    if 'nan' in value or value == '1e-7':   # the other values are refused by the CLI parser itself
        assert proc.returncode == 1 and '--reject-px must be 0, or a number from 1e-6 to 1000' in proc.stderr
    assert not (tmp_path / 'out').exists()


def test_reject_px_leaving_too_few_frames_exits_1(tmp_path: Path, frames) -> None:
    """H-G3: when rejection drops a frame and under 3 remain, nothing is saved."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [frames[0][0], frames[1][0], _outlier_frames()[1]])
    proc = _run(dataset, tmp_path / 'out', grid, ['pinhole'], ('--reject-px', '2.0'))
    assert proc.returncode == 1, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'rejection leaves camera 0 with 2 frame(s)' in proc.stderr
    for name in REJECT_FILES:
        assert not (tmp_path / 'out' / name).exists(), name


def test_reject_px_with_holdout_and_four_terms(tmp_path: Path, frames) -> None:
    """H-G3: rejection works with held-out scoring and the four-term preset; held-out frames are never rejected."""
    few, many = _outlier_frames()
    images = [f[0] for f in frames]
    images[3] = few                      # index 3 is held out by --holdout-every 4
    images.append(many)                  # index 12 is a training frame
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, images)
    proc = _run(dataset, tmp_path / 'out', grid, ['pinhole-radtan8'],
                ('--reject-px', '2.0', '--holdout-every', '4', '--radtan8-terms', '4'))
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    with open(tmp_path / 'out' / 'per_image_reprojection.csv') as f:
        rows = list(csv.DictReader(f))
    held = [r for r in rows if r['holdout'] == '1']
    assert len(held) == 3 and rows[3]['holdout'] == '1'
    assert all(r['num_rejected'] == '0' and r['frame_dropped'] == '0' for r in held)
    assert rows[3]['num_projected'] == rows[3]['num_corners']
    assert float(rows[3]['max_px']) > 2.0 * H / 800.0   # it had corners a training frame would lose
    assert rows[-1]['frame_dropped'] == '1'
    status = json.loads((tmp_path / 'out' / 'run_status.json').read_text())
    assert status['radtan8_terms'] == 4 and status['reject']['frames_dropped'] == 1
    assert status['holdout']['corners'] == sum(int(r['num_projected']) for r in held) > 0
    (intr,) = _intrinsics(tmp_path / 'out')
    assert all(intr[k] == 0.0 for k in ('k3', 'k4', 'k5', 'k6')), intr


def _run_gui(dataset: Path, result: Path, grid: Path, cam_types: list[str], press: tuple[str, ...],
             extra: tuple[str, ...] = (), dataset_type: str = 'euroc') -> subprocess.CompletedProcess[str]:
    """Run basalt_calibrate with scripted button presses and no window."""
    assert BINARY.is_file(), f'build basalt_calibrate first, or set BASALT_CALIBRATE: {BINARY}'
    cmd = [str(BINARY), '--dataset-path', str(dataset), '--dataset-type', dataset_type, '--aprilgrid', str(grid),
           '--result-path', str(result), '--cam-types', *cam_types, '--gui-quit', *extra]
    if press:
        cmd += ['--gui-press', *press]
    return subprocess.run(cmd, capture_output=True, text=True, timeout=600, env=_no_window_env())


def _no_window_env() -> dict[str, str]:
    """Environment with no display, so a run that needs one fails."""
    hidden = ('DISPLAY', 'WAYLAND_DISPLAY')
    return {key: value for key, value in os.environ.items() if key not in hidden}


def test_gui_quit_opens_no_window(tmp_path: Path, frames) -> None:
    """--gui-press with --gui-quit runs with no display, and the old window's flag is gone."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    scripted = _run_gui(dataset, tmp_path / 'out', grid, ['pinhole'], ('load_dataset',))
    assert scripted.returncode == 0, scripted.stdout[-2000:] + scripted.stderr[-2000:]
    # The old window is removed, so its flag is refused before anything is read.
    cmd = [str(BINARY), '--pangolin', '--dataset-path', str(dataset), '--dataset-type', 'euroc', '--aprilgrid',
           str(grid), '--result-path', str(tmp_path / 'window'), '--cam-types', 'pinhole']
    window = subprocess.run(cmd, capture_output=True, text=True, timeout=60, env=_no_window_env())
    assert window.returncode != 0 and '--pangolin' in window.stderr, window.stderr[-2000:]
    assert not (tmp_path / 'window').exists()


CAMERA_BUTTONS = ('run_all', 'load_dataset', 'detect_corners', 'init_cam_intr', 'init_cam_poses', 'init_cam_extr',
                  'init_opt', 'optimize', 'save_calib', 'compute_vign')


WARM_CAMERA_CODE = 0


def test_gui_quit_presses_every_camera_button_without_a_window(tmp_path: Path, frames) -> None:
    """Every button, before and after load_dataset and after a solve, runs with no window and no display."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    cold = _run_gui(dataset, tmp_path / 'cold', grid, ['pinhole-radtan8'], CAMERA_BUTTONS[2:])
    assert cold.returncode == 1, cold.stdout[-2000:] + cold.stderr[-2000:]
    press = ('load_dataset', *CAMERA_BUTTONS[2:], 'run_all', *CAMERA_BUTTONS[2:])
    proc = _run_gui(dataset, tmp_path / 'out', grid, ['pinhole-radtan8'], press)
    assert proc.returncode == WARM_CAMERA_CODE, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'run_all finished with exit code 0' in proc.stdout


def _num_points(stdout: str) -> list[int]:
    """Corner count of every optimiser step, from its 'Current error' line."""
    return [int(line.split(' num_points ')[1].split()[0]) for line in stdout.splitlines()
            if line.startswith('Current error:')]


ALL_OPTIONS = ('--reject-px', '2.0', '--holdout-every', '4', '--radtan8-terms', '4')


@pytest.mark.parametrize('press', [('run_all',), ('run_all', 'run_all')])
@pytest.mark.parametrize('extra', [(), ALL_OPTIONS])
def test_gui_run_all_writes_the_headless_files(tmp_path: Path, frames, press: tuple[str, ...],
                                               extra: tuple[str, ...]) -> None:
    """H-G7: run_all gives the three files of a --no-gui run byte for byte, also when pressed twice."""
    few, many = _outlier_frames()
    images = [f[0] for f in frames]
    images[3] = few
    images.append(many)
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, images)
    headless = _run(dataset, tmp_path / 'headless', grid, ['pinhole-radtan8'], extra)
    assert headless.returncode == 0, headless.stdout[-3000:] + headless.stderr[-3000:]

    gui = _run_gui(dataset, tmp_path / 'gui', grid, ['pinhole-radtan8'], press, extra)
    assert gui.returncode == 0, gui.stdout[-3000:] + gui.stderr[-3000:]
    assert gui.stdout.count('run_all finished with exit code 0') == len(press)
    for name in REJECT_FILES:
        assert (tmp_path / 'gui' / name).read_bytes() == (tmp_path / 'headless' / name).read_bytes(), name
    if extra:
        status = json.loads((tmp_path / 'gui' / 'run_status.json').read_text())
        assert status['radtan8_terms'] == 4 and status['holdout']['corners'] > 0
        assert status['reject']['frames_dropped'] == 1


@pytest.mark.parametrize('content', ['', '{"value0": {"T_imu_cam": ['])
def test_gui_load_dataset_survives_an_unreadable_calibration(tmp_path: Path, frames, content: str) -> None:
    """A truncated or empty calibration.json in the result folder ended the GUI at load_dataset."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    result = tmp_path / 'gui'
    result.mkdir()
    (result / 'calibration.json').write_text(content)
    gui = _run_gui(dataset, result, grid, ['pinhole'], ('load_dataset', 'run_all'))
    assert gui.returncode == 0, gui.stdout[-3000:] + gui.stderr[-3000:]
    assert 'calibration.json cannot be read' in gui.stderr
    assert _intrinsics(result)[0]['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)


def test_gui_optimize_refused_after_run_all(tmp_path: Path, frames) -> None:
    """H-G7: after run_all the held-out frames are in the solver, so a manual step must not run."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    extra = ('--holdout-every', '4')
    headless = _run(dataset, tmp_path / 'headless', grid, ['pinhole'], extra)
    assert headless.returncode == 0, headless.stdout[-3000:] + headless.stderr[-3000:]

    gui = _run_gui(dataset, tmp_path / 'gui', grid, ['pinhole'],
                   ('run_all', 'init_opt', 'run_all', 'optimize', 'save_calib'), extra)
    # The refused optimize is the failed press.
    assert gui.returncode == 1, gui.stdout[-3000:] + gui.stderr[-3000:]
    assert 'press init_opt before optimising' in gui.stderr
    assert _num_points(gui.stdout) == 2 * _num_points(headless.stdout)
    assert (tmp_path / 'gui' / 'calibration.json').read_bytes() == \
        (tmp_path / 'headless' / 'calibration.json').read_bytes()


@pytest.mark.parametrize('extra', [(), ('--holdout-every', '4')])
def test_gui_init_opt_starts_a_fresh_problem(tmp_path: Path, frames, extra: tuple[str, ...]) -> None:
    """H-G7: init_opt replaces the solver's frames instead of adding to them, and ignores run_all options."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    gui = _run_gui(dataset, tmp_path / 'gui', grid, ['pinhole'],
                   ('run_all', 'init_opt', 'init_opt', 'optimize'), extra)
    assert gui.returncode == 0, gui.stdout[-3000:] + gui.stderr[-3000:]
    assert 'press init_opt before optimising' not in gui.stderr
    before, after = gui.stdout.split('run_all finished with exit code 0')
    assert _num_points(before)[0] == (9 if extra else 12) * ALL_CORNERS
    assert _num_points(after) == [12 * ALL_CORNERS]


def test_gui_init_opt_frees_the_four_term_preset(tmp_path: Path, frames) -> None:
    """H-G7: the preset belongs to run_all; a manual solve after init_opt estimates all eight terms."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    gui = _run_gui(dataset, tmp_path / 'gui', grid, ['pinhole-radtan8'],
                   ('run_all', 'init_opt', 'optimize', 'save_calib'), ('--radtan8-terms', '4'))
    assert gui.returncode == 0, gui.stdout[-3000:] + gui.stderr[-3000:]
    (intr,) = _intrinsics(tmp_path / 'gui')
    assert all(intr[k] != 0.0 for k in ('k3', 'k4', 'k5', 'k6')), intr
    # The status and report of run_all were left beside this calibration and said that it has four terms.
    assert set(_result_files(tmp_path / 'gui')) == {'calibration.json'}


def test_gui_quit_returns_the_run_all_exit_code(tmp_path: Path, frames) -> None:
    """H-G7: a failed run_all is visible to a script, and leaves no result behind."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [frames[0][0]])
    gui = _run_gui(dataset, tmp_path / 'gui', grid, ['pinhole'], ('run_all',))
    assert gui.returncode == 1, gui.stdout[-3000:] + gui.stderr[-3000:]
    assert 'run_all finished with exit code 1' in gui.stdout
    assert not (tmp_path / 'gui' / 'calibration.json').exists()


def test_gui_press_bad_use_refused(tmp_path: Path, frames) -> None:
    """H-G7: an unknown button name is refused before anything runs, and --gui-press needs the GUI."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames[:4]])
    gui = _run_gui(dataset, tmp_path / 'gui', grid, ['pinhole'], ('run_all', 'run_everything'))
    assert gui.returncode == 1 and "unknown button 'run_everything'" in gui.stderr
    assert not (tmp_path / 'gui').exists()
    proc = _run(dataset, tmp_path / 'out', grid, ['pinhole'], ('--gui-press', 'run_all'))
    assert proc.returncode == 1 and 'cannot be used with --no-gui' in proc.stderr
    assert not (tmp_path / 'out').exists()


def test_gui_stepwise_buttons_then_run_all(tmp_path: Path, frames) -> None:
    """H-G7: a scripted press waits for detection, the buttons give a calibration, and run_all accepts their cache."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    headless = _run(dataset, tmp_path / 'headless', grid, ['pinhole'])
    assert headless.returncode == 0, headless.stdout[-3000:] + headless.stderr[-3000:]

    chain = ('load_dataset', 'detect_corners', 'init_cam_intr', 'init_cam_poses', 'init_cam_extr', 'init_opt',
             *['optimize'] * 30, 'save_calib')
    gui = _run_gui(dataset, tmp_path / 'gui', grid, ['pinhole'], chain)
    assert gui.returncode == 0, gui.stdout[-3000:] + gui.stderr[-3000:]
    assert 'No corners detected' not in gui.stderr
    (step,), (ref,) = _intrinsics(tmp_path / 'gui'), _intrinsics(tmp_path / 'headless')
    assert step['fx'] == pytest.approx(ref['fx'], rel=1e-6)

    again = _run_gui(dataset, tmp_path / 'gui', grid, ['pinhole'], ('run_all',))
    assert again.returncode == 0, again.stdout[-3000:] + again.stderr[-3000:]
    for name in REJECT_FILES:
        assert (tmp_path / 'gui' / name).read_bytes() == (tmp_path / 'headless' / name).read_bytes(), name


def test_gui_run_all_keeps_files_when_cache_has_no_stamp(tmp_path: Path, frames) -> None:
    """H-G7: a refused run_all removes nothing, and init_opt after it reports instead of crashing."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    first = _run(dataset, tmp_path / 'out', grid, ['pinhole'])
    assert first.returncode == 0, first.stdout[-3000:] + first.stderr[-3000:]
    saved = (tmp_path / 'out' / 'calibration.json').read_bytes()
    (tmp_path / 'out' / 'calib-cam_dataset_stamp.txt').unlink()

    gui = _run_gui(dataset, tmp_path / 'out', grid, ['pinhole'], ('run_all', 'init_opt'))
    assert gui.returncode == 1, gui.stdout[-3000:] + gui.stderr[-3000:]
    assert 'without a dataset stamp' in gui.stderr and 'nothing to initialise' in gui.stderr
    assert (tmp_path / 'out' / 'calibration.json').read_bytes() == saved


def test_gui_failed_run_all_leaves_nothing_to_save(tmp_path: Path, frames) -> None:
    """H-G7: after a failed run_all, save_calib, init_opt and compute_vign have no model to work on."""
    grid = _aprilgrid(tmp_path)
    blank = np.full_like(frames[0][0], 255)
    dataset = _mono_dataset(tmp_path, [frames[0][0], frames[1][0], blank, blank])
    gui = _run_gui(dataset, tmp_path / 'gui', grid, ['pinhole'],
                   ('run_all', 'save_calib', 'init_opt', 'compute_vign', 'optimize'))
    assert gui.returncode == 1, gui.stdout[-3000:] + gui.stderr[-3000:]
    assert 'usable frame(s)' in gui.stderr and 'run_all finished with exit code 1' in gui.stdout
    assert not (tmp_path / 'gui' / 'calibration.json').exists()


def test_gui_save_calib_after_run_all_keeps_stereo_result(tmp_path: Path, many_frames) -> None:
    """H-G7: the held-out fit moves the extrinsics; save_calib must still write what run_all saved."""
    grid = _aprilgrid(tmp_path)
    dataset = _stereo_dataset(tmp_path, many_frames[:12])
    extra = ('--holdout-every', '4')
    headless = _run(dataset, tmp_path / 'headless', grid, ['pinhole', 'pinhole'], extra)
    assert headless.returncode == 0, headless.stdout[-3000:] + headless.stderr[-3000:]
    gui = _run_gui(dataset, tmp_path / 'gui', grid, ['pinhole', 'pinhole'], ('run_all', 'save_calib'), extra)
    assert gui.returncode == 0, gui.stdout[-3000:] + gui.stderr[-3000:]
    assert (tmp_path / 'gui' / 'calibration.json').read_bytes() == \
        (tmp_path / 'headless' / 'calibration.json').read_bytes()


def test_gui_quit_exit_code_reports_a_failed_button(tmp_path: Path, frames) -> None:
    """H-G7: a stepwise button that cannot do its work gives exit 1, one that can gives 0."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames[:4]])
    gui = _run_gui(dataset, tmp_path / 'b', grid, ['pinhole'], ('load_dataset', 'init_opt'))
    assert gui.returncode == 1 and 'nothing to initialise' in gui.stderr
    ok = _run_gui(dataset, tmp_path / 'c', grid, ['pinhole'], ('load_dataset',))
    assert ok.returncode == 0, ok.stdout[-3000:] + ok.stderr[-3000:]


def test_gui_buttons_report_their_own_failure(tmp_path: Path, frames) -> None:
    """H-G7: a cache loaded by load_dataset must not make a button that did nothing report success."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    first = _run(dataset, tmp_path / 'out', grid, ['pinhole'])
    assert first.returncode == 0, first.stdout[-3000:] + first.stderr[-3000:]
    (tmp_path / 'out' / 'calib-cam_detected_corners.cereal').unlink()
    for button in ('init_cam_intr', 'init_cam_poses'):
        gui = _run_gui(dataset, tmp_path / 'out', grid, ['pinhole'], ('load_dataset', button))
        assert gui.returncode == 1, button + gui.stdout[-2000:] + gui.stderr[-2000:]
        assert 'No corners detected' in gui.stderr

    vign = _run_gui(dataset, tmp_path / 'out', grid, ['pinhole'], ('load_dataset', 'compute_vign'))
    assert vign.returncode == 1 and 'compute_vign needs a solved calibration' in vign.stderr

    blank = np.full_like(frames[0][0], 255)
    empty = _mono_dataset(tmp_path, [blank] * 3, name='blank')
    none = _run_gui(empty, tmp_path / 'blank_detect', grid, ['pinhole'], ('load_dataset', 'detect_corners'))
    assert none.returncode == 1, none.stdout[-2000:] + none.stderr[-2000:]
    gui = _run_gui(empty, tmp_path / 'blank_out', grid, ['pinhole'],
                   ('load_dataset', 'detect_corners', 'init_cam_intr', 'save_calib'))
    assert gui.returncode == 1, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert 'no finite calibration to save' in gui.stderr
    assert not (tmp_path / 'blank_out' / 'calibration.json').exists()

    fresh = _run_gui(dataset, tmp_path / 'fresh', grid, ['pinhole'], ('load_dataset', 'save_calib', 'compute_vign'),
                     ('--output-format', 'yaml'))
    assert fresh.returncode == 1, fresh.stdout[-2000:] + fresh.stderr[-2000:]
    assert not (tmp_path / 'fresh' / 'calibration.yaml').exists()


def test_gui_optimize_needs_init_opt(tmp_path: Path, frames) -> None:
    """H-G7: optimize without init_opt, or after init_cam_intr replaced the calibration, is refused, not run."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    start = ('load_dataset', 'detect_corners', 'init_cam_intr', 'init_cam_poses')
    for name, press in (('skipped', (*start, 'optimize')),
                        ('replaced', (*start, 'init_cam_extr', 'init_opt', 'optimize', 'init_cam_intr', 'optimize'))):
        gui = _run_gui(dataset, tmp_path / name, grid, ['pinhole'], press)
        assert gui.returncode == 1, name + gui.stdout[-2000:] + gui.stderr[-2000:]
        assert gui.stderr.count('press init_opt before optimising') == 1, name
        assert len(_num_points(gui.stdout)) == (0 if name == 'skipped' else 1), name


@contextlib.contextmanager
def _in_the_way(path: Path, kind: str) -> Iterator[None]:
    """Make a write to path fail: a folder of that name, a full disk, or a read-only file."""
    if kind == 'folder':
        path.mkdir()
    elif kind == 'full':
        path.symlink_to('/dev/full')   # opens, then refuses every write
    else:
        path.chmod(0o444)
    try:
        yield
    finally:
        if kind == 'folder':
            path.rmdir()
        elif kind == 'full':
            path.unlink(missing_ok=True)
        else:
            path.chmod(0o644)


def _blocked_saves(out: Path) -> list[tuple[contextlib.AbstractContextManager[None], tuple[str, ...], str]]:
    """Ways a save into out fails: what is in the way, the options, and the error expected."""
    yaml = ('--output-format', 'yaml')
    saves = [(_in_the_way(out / 'calibration.yaml', 'folder'), yaml, 'calibration.yaml: not a regular file'),
             (_in_the_way(out / 'calibration.yaml.tmp', 'full'), yaml, 'calibration.yaml: the write stopped short'),
             (_in_the_way(out / 'calibration.json.tmp', 'full'), (), 'calibration.json: the write stopped short')]
    if os.geteuid() != 0:   # root may write into a read-only file
        saves.append((_in_the_way(out / 'calibration.json', 'read-only'), (), 'calibration.json: it is read-only'))
    return saves


def test_gui_save_calib_reports_a_failed_write(tmp_path: Path, frames) -> None:
    """save_calib that cannot write exits 1 and leaves the earlier calibration.json byte for byte."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    first = _run(dataset, tmp_path / 'out', grid, ['pinhole'])
    assert first.returncode == 0, first.stdout[-3000:] + first.stderr[-3000:]

    out = tmp_path / 'out'
    before = (out / 'calibration.json').read_bytes()
    for block, extra, message in _blocked_saves(out):
        with block:
            gui = _run_gui(dataset, out, grid, ['pinhole'], ('load_dataset', 'save_calib'), extra)
            assert gui.returncode == 1, message + gui.stdout[-2000:] + gui.stderr[-2000:]
            assert message in gui.stderr and 'Saved calibration' not in gui.stdout, gui.stderr[-2000:]
            assert (out / 'calibration.json').read_bytes() == before, message
            assert not (out / 'calibration.json.tmp').exists(), message


@pytest.mark.skipif(os.geteuid() == 0, reason='root can write into a read-only folder')
def test_gui_run_all_survives_an_unwritable_folder(tmp_path: Path, frames) -> None:
    """H-G7: a run_all that cannot write its files gives exit 1 instead of ending the program, and can be repeated."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    out = tmp_path / 'out'
    first = _run(dataset, out, grid, ['pinhole'])
    assert first.returncode == 0, first.stdout[-3000:] + first.stderr[-3000:]
    for name in REJECT_FILES:
        (out / name).unlink()
    out.chmod(0o555)   # the caches and the stamp can still be rewritten, new files cannot be made
    try:
        # The later presses show the GUI is still usable: a second run_all aborts if the first left its state set.
        gui = _run_gui(dataset, out, grid, ['pinhole'], ('run_all', 'run_all', 'save_calib', 'init_opt'),
                       ('--output-format', 'yaml'))
    finally:
        out.chmod(0o755)
    assert gui.returncode == 1, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert gui.stderr.count('the folder cannot be written') == 2 and str(out) in gui.stderr, gui.stderr[-2000:]
    assert gui.stdout.count('run_all finished with exit code 1') == 2, gui.stdout[-2000:]
    assert 'no finite calibration to save' in gui.stderr and 'nothing to initialise' in gui.stderr, gui.stderr[-2000:]


@pytest.mark.parametrize('press', [None, ('run_all',), ('load_dataset', 'detect_corners')])
@pytest.mark.parametrize('cache_name', ['calib-cam_detected_corners.cereal', 'calib-cam_init_poses.cereal'])
def test_truncated_cache_counts_as_no_cache(tmp_path: Path, frames, press: tuple[str, ...] | None,
                                            cache_name: str) -> None:
    """A corner or pose cache that stops part way ended the program at load; it is reported and made again."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    out = tmp_path / 'out'
    first = _run(dataset, out, grid, ['pinhole'])
    assert first.returncode == 0, first.stdout[-3000:] + first.stderr[-3000:]
    saved = (out / 'calibration.json').read_bytes()
    cache = out / cache_name
    data = cache.read_bytes()
    cache.write_bytes(data[:-16])

    proc = (_run(dataset, out, grid, ['pinhole']) if press is None
            else _run_gui(dataset, out, grid, ['pinhole'], press))
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert f'{cache_name} cannot be read' in proc.stderr, proc.stderr[-2000:]
    assert (out / 'calibration.json').read_bytes() == saved
    if press is None or press == ('run_all',) or 'corners' in cache_name:
        assert cache.read_bytes() == data


@pytest.mark.parametrize('press', [None, ('run_all',)])
def test_pose_cache_that_cannot_be_written_stops_the_run(tmp_path: Path, frames,
                                                         press: tuple[str, ...] | None) -> None:
    """A full disk at the pose cache ended a --no-gui run with an abort; it exits 1 and saves nothing."""
    out = tmp_path / 'out'
    out.mkdir()
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    with _in_the_way(out / 'calib-cam_init_poses.cereal.tmp', 'full'):
        proc = (_run(dataset, out, _aprilgrid(tmp_path), ['pinhole']) if press is None
                else _run_gui(dataset, out, _aprilgrid(tmp_path), ['pinhole'], press))
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'calib-cam_init_poses.cereal: Failed to write' in proc.stderr, proc.stderr[-2000:]
    assert not (out / 'calibration.json').exists()


def test_failed_save_gives_exit_1_without_the_gui(tmp_path: Path, frames) -> None:
    """--no-gui --output-format yaml into a folder it cannot write the YAML to ended with an uncaught exception."""
    out = tmp_path / 'out'
    out.mkdir()
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    with _in_the_way(out / 'calibration.yaml.tmp', 'full'):
        proc = _run(dataset, out, _aprilgrid(tmp_path), ['pinhole'], ('--output-format', 'yaml'))
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'calibration.yaml: the write stopped short' in proc.stderr, proc.stderr[-2000:]
    assert not any((out / name).exists() for name in ('calibration.json', 'calibration.yaml', 'run_status.json'))


GOOD_GRID = {'tagCols': 6, 'tagRows': 6, 'tagSize': 0.088, 'tagSpacing': 0.3}


@pytest.mark.parametrize('grid_text', ['', '{"tagCols": 6', None, *(json.dumps({**GOOD_GRID, **bad}) for bad in (
    {'tagCols': 0}, {'tagCols': 101}, {'tagSize': 0}, {'tagSpacing': -1}))])
def test_bad_aprilgrid_file_is_an_error(tmp_path: Path, frames, grid_text: str | None) -> None:
    """A grid file that is missing, cut short or has no tags ended both programs with an abort."""
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames[:3]])
    grid = tmp_path / 'bad_grid.json'
    if grid_text is not None:
        grid.write_text(grid_text)
    proc = _run(dataset, tmp_path / 'out', grid, ['pinhole'])
    assert proc.returncode == 1 and proc.stderr.startswith('ERROR: '), proc.stderr[-2000:]
    assert str(grid) in proc.stderr, proc.stderr[-2000:]
    imu = _run_imu_gui(dataset, tmp_path / 'out', grid, ('load_dataset',), dataset_type='euroc')
    assert imu.returncode == 1 and 'ERROR: ' in imu.stderr, imu.stderr[-2000:]


def _damage_euroc(dataset: Path, images: list[np.ndarray]) -> None:
    """Break three images in three ways and add a blank and a half-written line to data.csv."""
    cam = dataset / 'mav0' / 'cam0'
    lines = (cam / 'data.csv').read_text().splitlines()
    names = [line.split(',')[1].strip() for line in lines if line and not line.startswith('#')]
    (cam / 'data' / names[0]).write_bytes(b'not an image')
    (cam / 'data' / names[1]).unlink()
    cv2.imwrite(str(cam / 'data' / names[2]), np.dstack([images[2]] * 4))   # four channels
    (cam / 'data.csv').write_text('\n'.join([*lines, '', '123', '']) + '\n')


def test_readmit_frames_changes_nothing_when_no_frame_was_left_out(tmp_path: Path, frames) -> None:
    """--readmit-frames solves again only when the solved lens gives a frame a first pose it lacked."""
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    grid = _aprilgrid(tmp_path)
    for name, extra in (('off', ()), ('on', ('--readmit-frames',))):
        proc = _run(dataset, tmp_path / name, grid, ['pinhole'], ('--holdout-every', '4', *extra))
        assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    on = json.loads((tmp_path / 'on' / 'run_status.json').read_text())
    off = json.loads((tmp_path / 'off' / 'run_status.json').read_text())
    assert on.pop('frames_readmitted') == 0 and 'frames_readmitted' not in off, (on, off)
    on['dataset_path'] = off['dataset_path']
    assert on == off
    for name in ('calibration.json', 'per_image_reprojection.csv'):
        assert (tmp_path / 'on' / name).read_bytes() == (tmp_path / 'off' / name).read_bytes(), name


def test_curved_lens_model_from_a_pinhole_start_is_reported(tmp_path: Path, frames) -> None:
    """ds and kb4 started from a pinhole fit lost most frames of a recording with exit 0 and nothing said."""
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    grid = _aprilgrid(tmp_path)
    proc = _run(dataset, tmp_path / 'ds', grid, ['ds'])
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'the first guess for camera 0 is a pinhole fit' in proc.stderr, proc.stderr[-3000:]
    proc = _run(dataset, tmp_path / 'pinhole', grid, ['pinhole'])
    assert proc.returncode == 0 and 'is a pinhole fit' not in proc.stderr, proc.stderr[-3000:]


def test_euroc_files_that_cannot_be_used_are_skipped(tmp_path: Path, frames) -> None:
    """An undecodable image became 0 x 0, a four-channel one aborted, and a blank csv line was read as a frame."""
    images = [f[0] for f in frames]
    dataset = _mono_dataset(tmp_path, images)
    _damage_euroc(dataset, images)
    proc = _run(dataset, tmp_path / 'out', _aprilgrid(tmp_path), ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert proc.stderr.count('frame skipped') == 2, proc.stderr[-2000:]
    assert 'ignored 1 line(s)' in proc.stderr, proc.stderr[-2000:]
    status = json.loads((tmp_path / 'out' / 'run_status.json').read_text())
    assert status['frames_used'] == [len(frames) - 3] and status['frames_usable'] == status['frames_used']
    assert _intrinsics(tmp_path / 'out')[0]['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)


def test_gui_run_all_returns_2_when_not_settled(tmp_path: Path, frames) -> None:
    """H-G7m: exit 2 comes through run_all, --gui-quit alone exits 0, and init_opt first is refused."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    out = tmp_path / 'out'
    assert _run_gui(dataset, out, grid, ['pinhole'], ()).returncode == 0
    first = _run_gui(dataset, out, grid, ['pinhole'], ('init_opt',))
    assert first.returncode == 1 and 'nothing to initialise' in first.stderr
    gui = _run_gui(dataset, out, grid, ['pinhole'], ('run_all',), ('--reject-px', '0.35'))
    assert gui.returncode == 2, gui.stdout[-2000:] + gui.stderr[-2000:]
    status = json.loads((out / 'run_status.json').read_text())
    assert status['exit_code'] == 2 and status['reject']['stable'] is False


def test_run_status_stays_json_with_a_quote_in_the_path(tmp_path: Path, frames) -> None:
    """The dataset path went into run_status.json unescaped."""
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames], name='a "quoted" \\ and\ttabbed set')
    proc = _run(dataset, tmp_path / 'out', _aprilgrid(tmp_path), ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    status = json.loads((tmp_path / 'out' / 'run_status.json').read_text())
    assert status['dataset_path'] == str(dataset)


def _result_files(folder: Path) -> dict[str, bytes]:
    """Every file directly in a folder that a solve writes, by name; caches and stamps are left out."""
    return {f.name: f.read_bytes() for f in folder.iterdir() if f.is_file() and not f.name.startswith('calib-cam')}


def _runs(result: Path) -> list[Path]:
    return sorted((result / 'runs').iterdir())


def test_failed_run_keeps_every_file_of_the_earlier_result(tmp_path: Path, frames) -> None:
    """A run that could not read its dataset had already deleted calibration.json, the YAML and the report."""
    grid = _aprilgrid(tmp_path)
    out = tmp_path / 'out'
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    first = _run(dataset, out, grid, ['pinhole'], ('--output-format', 'yaml'))
    assert first.returncode == 0, first.stdout[-3000:] + first.stderr[-3000:]
    before = _result_files(out)
    assert {'calibration.json', 'calibration.yaml', 'per_image_reprojection.csv', 'run_status.json'} <= set(before)
    for run in (_run(tmp_path / 'missing', out, grid, ['pinhole']),
                _run_gui(tmp_path / 'missing', out, grid, ['pinhole'], ('run_all',))):
        assert run.returncode == 1 and 'were kept' in run.stderr, run.stderr[-2000:]
        assert _result_files(out) == before


def test_every_run_is_kept_in_its_own_folder(tmp_path: Path, frames) -> None:
    """H-G7o: a second run replaced the first. Each is kept, and the result folder holds a copy of the newest."""
    grid = _aprilgrid(tmp_path)
    out = tmp_path / 'out'
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    assert _run(dataset, out, grid, ['pinhole'], ('--output-format', 'yaml')).returncode == 0
    first = _runs(out)
    assert [run.name[14:] for run in first] == ['_camera']
    kept = _result_files(first[0])
    assert kept == {name: (out / name).read_bytes() for name in (
        'calibration.json', 'calibration.yaml', 'per_image_reprojection.csv', 'run_status.json')}

    # A run that fails after the solve, here at a file it cannot replace, changes nothing and leaves no folder.
    before = _result_files(out)
    with _in_the_way(out / 'run_status.json.tmp', 'full'):
        failed = _run(dataset, out, grid, ['pinhole'], ('--radtan8-terms', '8', '--holdout-every', '4'))
    assert failed.returncode == 1 and 'were kept' in failed.stderr, failed.stderr[-2000:]
    assert _result_files(out) == before and _runs(out) == first

    if os.geteuid() != 0:   # root may write into a read-only file
        with _in_the_way(out / 'calibration.json', 'read-only'):
            failed = _run(dataset, out, grid, ['pinhole'])
        assert failed.returncode == 1 and 'calibration.json: it is read-only' in failed.stderr, failed.stderr[-2000:]
        assert 'num_points' not in failed.stdout, 'found only after the solve'
        assert _result_files(out) == before and _runs(out) == first

    # Two results of one program, most likely in the same second. Holding frames out makes them differ from the first.
    gui = _run_gui(dataset, out, grid, ['pinhole'], ('run_all', 'save_calib'), ('--holdout-every', '4'))
    assert gui.returncode == 0, gui.stdout[-2000:] + gui.stderr[-2000:]
    runs = _runs(out)
    assert [run.name[14:] for run in runs] == ['_camera'] * 3 and runs[0] == first[0]
    assert _result_files(runs[0]) == kept
    # The button saved what run_all saved, so the status and the report of run_all still belong to it.
    newest = {name: content for name, content in _result_files(out).items() if not name.endswith('.old')}
    assert newest == _result_files(runs[1]) and newest['calibration.json'] != kept['calibration.json']
    assert _result_files(runs[2]) == {'calibration.json': newest['calibration.json']}
    assert 'tmp' not in gui.stdout.split('Per-image reprojection report: ')[1].splitlines()[0].replace(str(out), '')


def test_save_without_yaml_moves_the_older_yaml_away(tmp_path: Path, frames) -> None:
    """The YAML of an earlier save stayed beside a new calibration.json."""
    grid = _aprilgrid(tmp_path)
    out = tmp_path / 'out'
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    assert _run(dataset, out, grid, ['pinhole'], ('--output-format', 'yaml')).returncode == 0
    yaml = (out / 'calibration.yaml').read_bytes()
    proc = _run(dataset, out, grid, ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert not (out / 'calibration.yaml').exists() and (out / 'calibration.yaml.old').read_bytes() == yaml
    assert 'calibration.yaml.old' in proc.stderr


def test_gui_load_dataset_leaves_out_a_calibration_for_other_cameras(tmp_path: Path, frames) -> None:
    """A one-camera calibration.json with a stereo set was read and written past its end."""
    grid = _aprilgrid(tmp_path)
    out = tmp_path / 'out'
    out.mkdir()
    mono = _run(_mono_dataset(tmp_path, [f[0] for f in frames], 'one_cam'), tmp_path / 'mono', grid, ['pinhole'])
    assert mono.returncode == 0, mono.stdout[-3000:] + mono.stderr[-3000:]
    shutil.copy(tmp_path / 'mono' / 'calibration.json', out)
    stereo = _stereo_dataset(tmp_path, frames)
    gui = _run_gui(stereo, out, grid, ['pinhole', 'pinhole'],
                   ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_cam_extr', 'init_opt', 'save_calib'))
    assert gui.returncode == 1, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert 'has 1 intrinsics, 1 extrinsics and 1 image sizes for a dataset of 2' in gui.stderr, gui.stderr[-2000:]
    assert len(_intrinsics(out)) == 1 and 'Saved calibration' not in gui.stdout


def test_gui_refused_load_leaves_nothing_of_the_earlier_one(tmp_path: Path, frames) -> None:
    """After a failed second load_dataset the buttons used the first one's corners with a null dataset."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    names = ('load_dataset', 'detect_corners', 'init_cam_intr', 'init_cam_poses')
    from_cache = tmp_path / 'out'
    assert _run_gui(dataset, from_cache, grid, ['pinhole'], names).returncode == 0
    env = _no_window_env()
    cmd = [str(BINARY), '--dataset-path', str(dataset), '--dataset-type', 'euroc', '--aprilgrid', str(grid),
           '--result-path', str(from_cache), '--cam-types', 'pinhole', '--gui-quit', '--gui-press',
           *names, *['init_cam_poses'] * 40, 'load_dataset', 'init_cam_intr', 'init_cam_extr', 'init_opt', 'optimize']
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env) as proc:
        assert proc.stdout is not None
        # Moved while init_cam_poses repeats, so the corners and poses stay in memory until the second load.
        for line in proc.stdout:
            if 'Done initial camera pose computation' in line:
                break
        shutil.move(dataset, tmp_path / 'moved')
        out, err = proc.communicate(timeout=600)
    assert proc.returncode == 1, out[-2000:] + err[-2000:]
    assert 'dataset has 0 camera(s)' in err and 'No corners detected' in err, err[-2000:]


def test_images_of_another_size_are_left_out(tmp_path: Path, frames) -> None:
    """Images of two sizes in one camera were solved together and moved the focal length, with exit 0."""
    images = [f[0] for f in frames]
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, images)
    data = sorted((dataset / 'mav0' / 'cam0' / 'data').glob('*.png'))
    for path in data[3:6]:
        small = cv2.resize(cv2.imread(str(path), cv2.IMREAD_UNCHANGED), None, fx=0.8, fy=0.8,
                           interpolation=cv2.INTER_AREA)
        cv2.imwrite(str(path), small)
    proc = _run(dataset, tmp_path / 'out', grid, ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert f'skipped 3 image(s) of camera 0 that are not {W} x {H} px' in proc.stderr, proc.stderr[-2000:]
    status = json.loads((tmp_path / 'out' / 'run_status.json').read_text())
    assert status['frames_used'] == [len(frames) - 3] and status['frames_usable'] == status['frames_used']
    assert _intrinsics(tmp_path / 'out')[0]['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)


def test_gui_detection_drops_the_poses_of_the_older_corners(tmp_path: Path, frames) -> None:
    """detect_corners wrote a new stamp beside the old pose cache, which then passed as this dataset's."""
    grid = _aprilgrid(tmp_path)
    out = tmp_path / 'out'
    first = _run(_mono_dataset(tmp_path, [f[0] for f in frames], 'first'), out, grid, ['pinhole'])
    assert first.returncode == 0, first.stdout[-3000:] + first.stderr[-3000:]
    other = _mono_dataset(tmp_path, [f[1] for f in frames], 'other')
    gui = _run_gui(other, out, grid, ['pinhole'], ('load_dataset', 'detect_corners'))
    assert gui.returncode == 0, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert not (out / 'calib-cam_init_poses.cereal').exists()


def test_damaged_list_length_in_a_cache_is_refused(tmp_path: Path, frames) -> None:
    """A damaged length in a cache asked for that many elements of memory before reading one."""
    grid = _aprilgrid(tmp_path)
    out = tmp_path / 'out'
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    assert _run(dataset, out, grid, ['pinhole']).returncode == 0
    saved = (out / 'calibration.json').read_bytes()
    # After the number of frames (8 bytes) come the stamp and camera of the first (16), then its corner count.
    cache = out / 'calib-cam_detected_corners.cereal'
    data = bytearray(cache.read_bytes())
    assert int.from_bytes(data[24:32], 'little') == 4 * TAG_COLS * TAG_ROWS
    data[24:32] = (40001).to_bytes(8, 'little')
    cache.write_bytes(data)
    # A pose count far past the end of the file.
    poses = out / 'calib-cam_init_poses.cereal'
    poses.write_bytes((2**40).to_bytes(8, 'little') + poses.read_bytes()[8:])
    proc = _run(dataset, out, grid, ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'longer than any AprilGrid' in proc.stderr, proc.stderr[-2000:]
    assert 'calib-cam_init_poses.cereal cannot be read' in proc.stderr, proc.stderr[-2000:]
    assert (out / 'calibration.json').read_bytes() == saved


@pytest.mark.parametrize('cx, code', [(30.0, 0), (-5000.0, 1)])
def test_gui_vignette_with_an_optical_centre_off_to_one_side(tmp_path: Path, frames, cx: float, code: int) -> None:
    """The spline was too short for a centre near or past the image edge, and compute_vign aborted."""
    grid = _aprilgrid(tmp_path)
    out = tmp_path / 'out'
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    assert _run(dataset, out, grid, ['pinhole']).returncode == 0
    calib = json.loads((out / 'calibration.json').read_text())
    calib['value0']['intrinsics'][0]['intrinsics'].update({'cx': cx, 'cy': 20.0})
    (out / 'calibration.json').write_text(json.dumps(calib))
    # init_opt with the cached poses computes the projections compute_vign needs; nothing is solved.
    gui = _run_gui(dataset, out, grid, ['pinhole'], ('load_dataset', 'init_opt', 'compute_vign'))
    assert gui.returncode == code, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert ('more than an image away' in gui.stderr) == (code == 1), gui.stderr[-2000:]


def test_euroc_16_bit_images_give_the_same_result(tmp_path: Path, frames) -> None:
    images = [f[0] for f in frames]
    grid = _aprilgrid(tmp_path)
    for name in ('eight', 'sixteen'):
        dataset = _mono_dataset(tmp_path, images, name)
        if name == 'sixteen':
            for path in (dataset / 'mav0' / 'cam0' / 'data').glob('*.png'):
                grey = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
                cv2.imwrite(str(path), grey.astype(np.uint16) << 8)
        assert _run(dataset, tmp_path / f'{name}_out', grid, ['pinhole']).returncode == 0
    assert (tmp_path / 'eight_out' / 'calibration.json').read_bytes() == \
        (tmp_path / 'sixteen_out' / 'calibration.json').read_bytes()


def test_euroc_lines_with_a_bad_stamp_or_exposure_are_left_out(tmp_path: Path, frames) -> None:
    """A stamp past the signed range became negative, and a half-written exposure line gave an unset value."""
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    mav0 = dataset / 'mav0'
    with (mav0 / 'cam0' / 'data.csv').open('a') as f:
        f.write('-5,neg.png\n18446744073709551615,huge.png\n')
    (mav0 / 'cam0' / 'exposure.csv').write_text(f'#t,exposure\n{s2e.FIRST_TIMESTAMP_NS},5000000\n{s2e.FIRST_TIMESTAMP_NS + 1}\n')
    (mav0 / 'imu0').mkdir(exist_ok=True)
    good = f'{s2e.FIRST_TIMESTAMP_NS},0,0,0,0,0,9.81\n'
    (mav0 / 'imu0' / 'data.csv').write_text('#t,w,a\n' + good + '-1,0,0,0,0,0,9.81\n18446744073709551615,0,0,0,0,0,9.81\n12,0,0\n')
    proc = _run(dataset, tmp_path / 'out', _aprilgrid(tmp_path), ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    for count, name in ((2, 'cam0/data.csv'), (1, 'exposure.csv'), (3, 'imu0/data.csv')):
        assert re.search(rf'ignored {count} line\(s\) of \S*{name}', proc.stderr), name + proc.stderr[-2000:]


def test_gui_steps_have_the_checks_of_run_all(tmp_path: Path, frames) -> None:
    """H-G7j: the single buttons took another dataset's cache, an unknown model and too few usable frames."""
    grid = _aprilgrid(tmp_path)
    out = tmp_path / 'out'
    first = _run(_mono_dataset(tmp_path, [f[0] for f in frames], 'first'), out, grid, ['pinhole'])
    assert first.returncode == 0, first.stdout[-3000:] + first.stderr[-3000:]
    other = _mono_dataset(tmp_path, [f[1] for f in frames], 'other')
    gui = _run_gui(other, out, grid, ['pinhole'], ('load_dataset', 'init_cam_intr'))
    assert gui.returncode == 1 and 'are from another dataset' in gui.stderr, gui.stderr[-2000:]
    assert 'No corners detected' in gui.stderr, gui.stderr[-2000:]

    start = ('load_dataset', 'detect_corners', 'init_cam_intr')
    gui = _run_gui(other, tmp_path / 'model', grid, ['fov'], (*start, 'save_calib'))
    assert gui.returncode == 1 and "unknown camera model 'fov'" in gui.stderr, gui.stderr[-2000:]
    assert not (tmp_path / 'model' / 'calibration.json').exists()

    two = _mono_dataset(tmp_path, [f[0] for f in frames[:2]], 'two')
    gui = _run_gui(two, tmp_path / 'two_out', grid, ['pinhole'],
                   (*start, 'init_cam_poses', 'init_cam_extr', 'init_opt', 'optimize'))
    assert gui.returncode == 1 and 'has 2 usable frame(s)' in gui.stderr, gui.stderr[-2000:]
    assert 'Current error' not in gui.stdout


def test_gui_vignette_and_extrinsics_after_the_steps(tmp_path: Path, frames) -> None:
    """H-G7m: the whole chain of single buttons, compute_vign included, works on a stereo set."""
    grid = _aprilgrid(tmp_path)
    out = tmp_path / 'out'
    gui = _run_gui(_stereo_dataset(tmp_path, frames), out, grid, ['pinhole', 'pinhole'],
                   ('load_dataset', 'detect_corners', 'init_cam_intr', 'init_cam_poses', 'init_cam_extr', 'init_opt',
                    *['optimize'] * 30, 'compute_vign', 'save_calib'))
    assert gui.returncode == 0, gui.stdout[-3000:] + gui.stderr[-3000:]
    assert _baseline_x(out) == pytest.approx(BASELINE[0], abs=1e-3)
    assert 'Saved vignette png files' in gui.stdout and list(out.glob('*.png'))


@pytest.mark.skipif(os.geteuid() == 0, reason='root can write into a read-only folder')
@pytest.mark.parametrize('press', [None, ('run_all',), ('load_dataset', 'detect_corners')])
def test_corner_cache_that_cannot_be_written_is_an_error(tmp_path: Path, frames,
                                                         press: tuple[str, ...] | None) -> None:
    """H-G7k13: a result folder the corner cache cannot be written to gives exit 1, not an abort from the detection thread."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    out = tmp_path / 'out'
    out.mkdir()
    out.chmod(0o555)
    try:
        run = (_run(dataset, out, grid, ['pinhole']) if press is None
               else _run_gui(dataset, out, grid, ['pinhole'], press))
    finally:
        out.chmod(0o755)
    assert run.returncode == 1, run.stdout[-2000:] + run.stderr[-2000:]
    # A whole run is refused before it detects anything; the button finds out when it writes the cache.
    message = 'corners not detected or not cached in' if press and len(press) > 1 else 'the folder cannot be written'
    assert message in run.stderr, run.stderr[-2000:]
    assert not list(out.iterdir())


@pytest.mark.parametrize('press', [None, ('run_all',)])
def test_failed_corner_cache_write_stops_the_run(tmp_path: Path, frames, press: tuple[str, ...] | None) -> None:
    """H-G7k13: when only the corner cache cannot be written the run still exits 1 and saves nothing."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    out = tmp_path / 'out'
    out.mkdir()
    # Opens, then refuses every write; the stamp and the result files stay writable.
    (out / 'calib-cam_detected_corners.cereal.tmp').symlink_to('/dev/full')
    run = (_run(dataset, out, grid, ['pinhole']) if press is None
           else _run_gui(dataset, out, grid, ['pinhole'], press))
    assert run.returncode == 1, run.stdout[-2000:] + run.stderr[-2000:]
    assert 'corners not detected or not cached in' in run.stderr, run.stderr[-2000:]
    assert 'no AprilGrid corners detected' in run.stderr, run.stderr[-2000:]
    assert sorted(f.name for f in out.iterdir()) == ['calib-cam_dataset_stamp.txt'], list(out.iterdir())
    assert Path('/dev/full').exists()


def test_gui_failed_detection_keeps_the_older_cache(tmp_path: Path, frames) -> None:
    """H-G7k13: a detection whose cache write fails leaves the cache of an earlier detection byte for byte."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    out = tmp_path / 'out'
    first = _run(dataset, out, grid, ['pinhole'])
    assert first.returncode == 0, first.stdout[-3000:] + first.stderr[-3000:]
    cache = out / 'calib-cam_detected_corners.cereal'
    data = cache.read_bytes()
    before = cache.stat()
    (out / 'calib-cam_detected_corners.cereal.tmp').symlink_to('/dev/full')
    gui = _run_gui(dataset, out, grid, ['pinhole'], ('load_dataset', 'detect_corners'))
    assert gui.returncode == 1, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert 'corners not detected or not cached in' in gui.stderr, gui.stderr[-2000:]
    # Detection gives the same bytes every time, so the file itself is checked, not only its content.
    after = cache.stat()
    assert cache.read_bytes() == data and (after.st_ino, after.st_mtime_ns) == (before.st_ino, before.st_mtime_ns)
    assert not (out / 'calib-cam_detected_corners.cereal.tmp').is_symlink() and Path('/dev/full').exists()


@pytest.mark.parametrize('press', [None, ('run_all',), ('load_dataset', 'detect_corners')])
def test_stamp_that_cannot_be_written_leaves_no_cache(tmp_path: Path, frames, press: tuple[str, ...] | None) -> None:
    """H-G7k13: detection that cannot write the dataset stamp exits 1 and leaves no cache beside a stamp that is not its own."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    out = tmp_path / 'out'
    stamp = out / 'calib-cam_dataset_stamp.txt'
    stamp.mkdir(parents=True)   # a folder of that name cannot be opened as a file
    (stamp / 'keep').touch()
    run = (_run(dataset, out, grid, ['pinhole']) if press is None
           else _run_gui(dataset, out, grid, ['pinhole'], press))
    assert run.returncode == 1, run.stdout[-2000:] + run.stderr[-2000:]
    assert run.stderr.count(f'ERROR: cannot write {stamp}') == 1, run.stderr[-2000:]
    # The cache was written and then taken away again; detection itself did not fail.
    assert 'corners not detected' not in run.stderr and 'its dataset stamp could not be written' in run.stderr
    assert [f.name for f in out.iterdir()] == [stamp.name], list(out.iterdir())


# --- ROS 2 bags and --cam-topics (H-G4) ---

IMU_BINARY = BINARY.parent / 'basalt_calibrate_imu'
BAG_TOPICS = ('/cam_a/image_raw', '/cam_b/image_raw')
BAG_IMU_TOPIC = '/imu/data'
BAG_STILL_IMU_TOPIC = '/aaa/imu'   # a second IMU that reports no rotation
BAG_MOCAP_TOPIC = '/mocap/pose'


def _write_bag(path: Path, pairs: list[tuple[np.ndarray, np.ndarray]], images: bool = True,
               tamper: Callable[[int, str, Any], None] | None = None, imu: bool = True,
               extra_imu_ns: tuple[int, ...] = (), mocap: bool = False, storage: str = 'mcap') -> Path:
    """Write the frame pairs as a two-camera bag with one IMU message per frame; skips without ROS 2.

    With images or imu False those topics are declared but hold no message. tamper(frame, topic, msg), if
    given, may change each message of a frame before it is written. extra_imu_ns adds IMU messages at those times.
    mocap adds a motion capture topic with one fixed pose per frame.
    """
    rosbag2_py = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import serialize_message
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import Image, Imu

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions('', ''))
    types = {BAG_TOPICS[0]: 'sensor_msgs/msg/Image', BAG_TOPICS[1]: 'sensor_msgs/msg/Image',
             BAG_IMU_TOPIC: 'sensor_msgs/msg/Imu'}
    if mocap:
        types[BAG_MOCAP_TOPIC] = 'geometry_msgs/msg/TransformStamped'
    for i, (name, msg_type) in enumerate(types.items()):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=msg_type, serialization_format='cdr'))

    def write(frame: int, topic: str, msg: Any, t_ns: int) -> None:
        if tamper is not None:
            tamper(frame, topic, msg)
        writer.write(topic, serialize_message(msg), t_ns)

    def imu_msg(t_ns: int) -> Any:
        msg = Imu()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t_ns, 10**9)
        msg.linear_acceleration.z = 9.81
        # About every axis, or the rotation to the IMU cannot be found; the frames are not a real motion anyway.
        t = t_ns * 1e-9
        msg.angular_velocity.x, msg.angular_velocity.y = float(np.sin(9 * t)), float(np.sin(14 * t + 1))
        msg.angular_velocity.z = float(np.sin(5 * t + 2))
        return msg

    for i, pair in enumerate(pairs):
        t_ns = s2e.FIRST_TIMESTAMP_NS + i * s2e.TIMESTAMP_STEP_NS
        stamp = imu_msg(t_ns).header.stamp
        if imu:
            write(i, BAG_IMU_TOPIC, imu_msg(t_ns), t_ns)
        if mocap:
            pose = TransformStamped()
            pose.header.stamp = stamp
            write(i, BAG_MOCAP_TOPIC, pose, t_ns)
        for topic, img in zip(BAG_TOPICS, pair if images else ()):
            msg = Image()
            msg.header.stamp = stamp
            msg.height, msg.width = img.shape
            msg.encoding, msg.step = 'mono8', img.shape[1]
            msg.data = img.tobytes()
            write(i, topic, msg, t_ns)
    for t_ns in extra_imu_ns:
        write(-1, BAG_IMU_TOPIC, imu_msg(t_ns), t_ns)
    del writer   # closes the bag
    return path


@pytest.fixture(scope='module')
def bag(tmp_path_factory, frames) -> Path:
    return _write_bag(tmp_path_factory.mktemp('bag') / 'two_cams', frames)


def _run_bag(bag_path: Path, result: Path, grid: Path, cam_types: list[str],
             topics: tuple[str, ...] = (), dataset_type: str = 'bag2',
             extra: tuple[str, ...] = ()) -> subprocess.CompletedProcess[str]:
    assert BINARY.is_file(), f'build basalt_calibrate first, or set BASALT_CALIBRATE: {BINARY}'
    cmd = [str(BINARY), '--no-gui', '--dataset-path', str(bag_path), '--dataset-type', dataset_type,
           '--aprilgrid', str(grid), '--result-path', str(result), '--cam-types', *cam_types]
    if topics:
        cmd += ['--cam-topics', *topics]
    return subprocess.run([*cmd, *extra], capture_output=True, text=True, timeout=600)


def _baseline_x(result: Path) -> float:
    calib = json.loads((result / 'calibration.json').read_text())['value0']
    return calib['T_imu_cam'][1]['px']


def test_bag_without_cam_topics_reads_every_camera(tmp_path: Path, bag: Path) -> None:
    result = tmp_path / 'result'
    proc = _run_bag(bag, result, _aprilgrid(tmp_path), ['pinhole', 'pinhole'])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'Number of cameras: 2' in proc.stdout and f'Camera 0: {BAG_TOPICS[0]}' in proc.stdout
    assert _baseline_x(result) == pytest.approx(BASELINE[0], abs=0.002)
    # The stamp gains no line without the option, so caches made before it stay valid.
    assert 'cam_topics' not in (result / 'calib-cam_dataset_stamp.txt').read_text()


@pytest.mark.parametrize('topic', BAG_TOPICS)
def test_bag_cam_topics_selects_one_camera(tmp_path: Path, bag: Path, topic: str) -> None:
    result = tmp_path / 'result'
    proc = _run_bag(bag, result, _aprilgrid(tmp_path), ['pinhole'], (topic,))
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'Number of cameras: 1' in proc.stdout and f'Camera 0: {topic}' in proc.stdout
    intr = _intrinsics(result)
    assert len(intr) == 1 and intr[0]['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)
    assert f'cam_topics={topic} \n' in (result / 'calib-cam_dataset_stamp.txt').read_text()


def test_bag_cam_topics_order_sets_camera_ids(tmp_path: Path, bag: Path) -> None:
    result = tmp_path / 'result'
    proc = _run_bag(bag, result, _aprilgrid(tmp_path), ['pinhole', 'pinhole'], BAG_TOPICS[::-1])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert f'Camera 0: {BAG_TOPICS[1]}' in proc.stdout and f'Camera 1: {BAG_TOPICS[0]}' in proc.stdout
    # Camera 1 is now the first topic, which sits on the other side of camera 0.
    assert _baseline_x(result) == pytest.approx(-BASELINE[0], abs=0.002)


@pytest.mark.parametrize('topics, message', [
    (('/nope',), "'/nope' is not an image topic of this bag"),
    ((BAG_IMU_TOPIC,), f"'{BAG_IMU_TOPIC}' is not an image topic of this bag"),
    ((BAG_TOPICS[0], BAG_TOPICS[0]), 'is given twice'),
    ((f'{BAG_TOPICS[0]} {BAG_TOPICS[1]}',), 'holds whitespace'),
])
def test_bag_cam_topics_bad_list_refused(tmp_path: Path, bag: Path, topics: tuple[str, ...], message: str) -> None:
    result = tmp_path / 'result'
    proc = _run_bag(bag, result, _aprilgrid(tmp_path), ['pinhole'] * len(topics), topics)
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert message in proc.stderr, proc.stderr[-2000:]
    assert not (result / 'calibration.json').exists()


def test_bag_corner_cache_of_another_topic_refused(tmp_path: Path, bag: Path) -> None:
    """Both topics have the same camera and frame counts; only the stamp's topic line tells them apart."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    proc = _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[1:])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'another dataset' in proc.stderr


TAMPERED_FRAME = 3


def _short_data(msg: Any) -> None:
    msg.data = bytes(msg.data)[:len(msg.data) // 2]


def _huge_step(msg: Any) -> None:
    msg.step = 2**31


def _long_frame_id(msg: Any) -> None:
    msg.header.frame_id = '9' * 25


@pytest.mark.parametrize('change, skipped_frames', [(_short_data, 1), (_huge_step, 1), (_long_frame_id, 0)])
def test_bag_image_that_does_not_fit_its_data_is_skipped(tmp_path: Path, frames, change, skipped_frames: int) -> None:
    """The reader trusted width, height and step against the data size, and std::stol threw on a long frame_id."""
    def tamper(frame: int, topic: str, msg: Any) -> None:
        if frame == TAMPERED_FRAME and topic == BAG_TOPICS[0]:
            change(msg)

    bag_path = _write_bag(tmp_path / 'tampered', frames, tamper=tamper)
    result = tmp_path / 'result'
    proc = _run_bag(bag_path, result, _aprilgrid(tmp_path), ['pinhole'], BAG_TOPICS[:1])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    # Every stage reads the frame again; it is reported once.
    skipped = [line for line in proc.stderr.splitlines() if 'frame skipped' in line]
    assert len(skipped) == skipped_frames, proc.stderr[-2000:]
    assert _intrinsics(result)[0]['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)


def _padded(msg: Any, encoding: str, channels: int, row_padding: int) -> None:
    """Store a mono8 message again in another encoding, each row followed by padding bytes of 255."""
    grey = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width)
    if encoding == 'mono16':
        rows = (grey.astype('<u2') << 8).view(np.uint8)
    else:
        rows = np.repeat(grey[:, :, None], channels, axis=2).reshape(msg.height, -1)
    padding = np.full((msg.height, row_padding), 255, np.uint8)
    msg.encoding, msg.step = encoding, rows.shape[1] + row_padding
    msg.data = np.hstack([rows, padding]).tobytes()


@pytest.mark.parametrize('encoding, channels', [('mono8', 1), ('mono16', 1), ('bgr8', 3), ('rgba8', 4)])
def test_bag_rows_with_padding_are_read(tmp_path: Path, frames, encoding: str, channels: int) -> None:
    """H-G4j10: the size check accepts a step longer than the row, and the padding is not taken for image."""
    bag_path = _write_bag(tmp_path / 'padded', frames, tamper=lambda frame, topic, msg: (
        _padded(msg, encoding, channels, 10) if topic in BAG_TOPICS else None))
    result = tmp_path / 'result'
    proc = _run_bag(bag_path, result, _aprilgrid(tmp_path), ['pinhole'], BAG_TOPICS[:1])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'skipped' not in proc.stderr, proc.stderr[-2000:]
    assert _intrinsics(result)[0]['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)


def test_bag_reports_cameras_out_of_step_and_replaced_images(tmp_path: Path, frames) -> None:
    """Images within 5 ms became one frame, and a second image of a camera replaced the first, with nothing said."""
    def late_right(frame: int, topic: str, msg: Any) -> None:
        if topic == BAG_TOPICS[1]:
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
                s2e.FIRST_TIMESTAMP_NS + frame * s2e.TIMESTAMP_STEP_NS + 3_000_000, 10**9)

    def repeated_stamp(frame: int, topic: str, msg: Any) -> None:
        if frame == 1 and topic in BAG_TOPICS:
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(s2e.FIRST_TIMESTAMP_NS + 1_000_000, 10**9)

    grid = _aprilgrid(tmp_path)
    proc = _run_bag(_write_bag(tmp_path / 'late', frames, tamper=late_right), tmp_path / 'r1', grid, ['pinhole'] * 2)
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'Largest stamp difference inside a frame: 3 ms' in proc.stdout, proc.stdout[-3000:]
    assert 'images up to 3 ms apart are treated as taken at the same time' in proc.stderr, proc.stderr[-3000:]
    assert 'were replaced' not in proc.stderr

    proc = _run_bag(_write_bag(tmp_path / 'twice', frames, tamper=repeated_stamp), tmp_path / 'r2', grid,
                    ['pinhole'] * 2)
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert '2 image(s) were replaced by a later image of the same camera' in proc.stderr, proc.stderr[-3000:]
    assert 'treated as taken at the same time' not in proc.stderr


def test_bag_with_an_unsupported_encoding_is_an_error(tmp_path: Path, frames) -> None:
    """An encoding the reader does not know ended the program, after an allocation from the unchecked size."""
    def tamper(frame: int, topic: str, msg: Any) -> None:
        if topic in BAG_TOPICS:
            msg.encoding, msg.width, msg.height = 'yuv422', 2**31, 2**31

    proc = _run_bag(_write_bag(tmp_path / 'yuv', frames, tamper=tamper), tmp_path / 'result', _aprilgrid(tmp_path),
                    ['pinhole'], BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert proc.stderr.count("encoding 'yuv422', which is not supported") == 1, proc.stderr[-2000:]
    assert 'no AprilGrid corners detected' in proc.stderr


@pytest.mark.parametrize('topic', [BAG_TOPICS[0], BAG_IMU_TOPIC, BAG_MOCAP_TOPIC])
def test_bag_with_a_stamp_before_1970_is_an_error(tmp_path: Path, frames, topic: str) -> None:
    """rclcpp::Time threw on a negative stamp and ended both programs."""
    def tamper(frame: int, name: str, msg: Any) -> None:
        if frame == TAMPERED_FRAME and name == topic:
            msg.header.stamp.sec = -5

    bag_path = _write_bag(tmp_path / 'negative', frames, tamper=tamper, mocap=True)
    proc = _run_bag(bag_path, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole'], BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'is damaged or holds a message with a bad timestamp' in proc.stderr, proc.stderr[-2000:]


def _cut_short(bag_path: Path, pattern: str) -> None:
    """Keep the first half of the bag's storage file; metadata.yaml still lists every message."""
    (storage,) = bag_path.glob(pattern)
    data = storage.read_bytes()
    storage.write_bytes(data[:len(data) // 2])


def test_bag_that_was_cut_short(tmp_path: Path, frames) -> None:
    """The SQLite reader threw and ended both programs; the MCAP reader stopped early without a word."""
    grid = _aprilgrid(tmp_path)
    sqlite = _write_bag(tmp_path / 'sqlite', frames, storage='sqlite3')
    _cut_short(sqlite, '*.db3')
    proc = _run_bag(sqlite, tmp_path / 'result', grid, ['pinhole'], BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'ERROR: ' in proc.stderr, proc.stderr[-2000:]
    imu = _run_imu_gui(sqlite, tmp_path / 'result', grid, ('load_dataset',), BAG_TOPICS[:1])
    assert imu.returncode == 1 and 'load_dataset did not finish' in imu.stderr, imu.stderr[-2000:]

    mcap = _write_bag(tmp_path / 'mcap', frames)
    (whole,) = mcap.glob('*.mcap')
    proc = _run_bag(whole, tmp_path / 'whole_result', grid, ['pinhole'], BAG_TOPICS[:1], 'mcap')
    assert proc.returncode == 0 and 'cut short' not in proc.stderr, proc.stderr[-2000:]
    _cut_short(mcap, '*.mcap')
    # Without metadata.yaml the message count comes from the damaged file itself.
    proc = _run_bag(whole, tmp_path / 'file_result', grid, ['pinhole'], BAG_TOPICS[:1], 'mcap')
    assert 'is cut short or was not closed' in proc.stderr, proc.stderr[-2000:]
    proc = _run_bag(mcap, tmp_path / 'mcap_result', grid, ['pinhole'], BAG_TOPICS[:1])
    assert 'WARNING: the bag lists 36 messages but only' in proc.stderr, proc.stderr[-2000:]


def test_bag_camera_with_every_frame_bad_is_refused(tmp_path: Path, frames) -> None:
    """The image size probe read past the last frame and a null image when no frame had both cameras."""
    def tamper(frame: int, topic: str, msg: Any) -> None:
        if topic == BAG_TOPICS[1]:
            _short_data(msg)

    bag_path = _write_bag(tmp_path / 'right_bad', frames, tamper=tamper)
    result = tmp_path / 'result'
    proc = _run_bag(bag_path, result, _aprilgrid(tmp_path), ['pinhole', 'pinhole'])
    assert proc.returncode == 1, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'no frame has an image from every camera' in proc.stderr, proc.stderr[-2000:]
    assert not (result / 'calibration.json').exists()


def test_bag_without_image_messages_is_refused(tmp_path: Path, frames) -> None:
    empty = _write_bag(tmp_path / 'no_images', frames, images=False)
    proc = _run_bag(empty, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole'], BAG_TOPICS[:1])
    assert proc.returncode == 1 and 'dataset has no images' in proc.stderr, proc.stderr[-2000:]


def test_cam_topics_refused_for_a_dataset_without_topics(tmp_path: Path, frames) -> None:
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole'], ('--cam-topics', '/cam'))
    assert proc.returncode == 1
    assert '--cam-topics needs a ROS 2 bag' in proc.stderr
    assert not (tmp_path / 'result' / 'calibration.json').exists()


def _run_imu_gui(bag_path: Path, result: Path, grid: Path, press: tuple[str, ...],
                 topics: tuple[str, ...] = (), extra: tuple[str, ...] = (),
                 dataset_type: str = 'bag2') -> subprocess.CompletedProcess[str]:
    """Run basalt_calibrate_imu with scripted button presses and no window."""
    assert IMU_BINARY.is_file(), f'build basalt_calibrate_imu first: {IMU_BINARY}'
    cmd = [str(IMU_BINARY), '--dataset-path', str(bag_path), '--dataset-type', dataset_type, '--aprilgrid', str(grid),
           '--result-path', str(result), '--gui-press', *press, '--gui-quit', *extra]
    if topics:
        cmd += ['--cam-topics', *topics]
    env = _no_window_env()
    return subprocess.run(cmd, capture_output=True, text=True, timeout=600, env=env)


def test_imu_stage_refuses_a_camera_count_other_than_the_calibration(tmp_path: Path, bag: Path) -> None:
    """A one-camera result with a two-camera bag read past the extrinsics; now the load is refused."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    proc = _run_imu_gui(bag, result, grid, ('load_dataset', 'detect_corners'))
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'dataset has 2 camera(s) but' in proc.stderr and 'calibration.json has 1' in proc.stderr
    # The presses stop at the first failure, so detect_corners is never reached.
    assert 'no dataset loaded' not in proc.stderr and 'Started detecting corners' not in proc.stdout
    ok = _run_imu_gui(bag, result, grid, ('load_dataset', 'detect_corners', 'init_cam_poses'), BAG_TOPICS[:1])
    assert ok.returncode == 0, ok.stdout[-2000:] + ok.stderr[-2000:]
    assert (result / 'calib-cam-imu_init_poses.cereal').is_file()


def test_imu_stage_refuses_fewer_extrinsics_than_intrinsics(tmp_path: Path, bag: Path) -> None:
    """A hand-edited calibration.json with a T_imu_cam entry missing read past T_i_c in the solver."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole', 'pinhole']).returncode == 0
    calib_file = result / 'calibration.json'
    calib = json.loads(calib_file.read_text())
    del calib['value0']['T_imu_cam'][1]
    calib_file.write_text(json.dumps(calib))
    proc = _run_imu_gui(bag, result, grid, ('load_dataset', 'detect_corners'))
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'has 2 intrinsics and 1 extrinsics' in proc.stderr, proc.stderr[-2000:]
    assert 'Started detecting corners' not in proc.stdout


@pytest.mark.parametrize('press, topics, message', [
    (('load_dataset',), (), 'No calibration found'),
    (('load_dataset',), ('/nope',), "'/nope' is not an image topic of this bag"),
    (('detect_corners',), (), 'no dataset loaded'),
    (('optimize',), (), 'no dataset loaded'),
    (('no_such_button',), (), "unknown button 'no_such_button'"),
])
def test_imu_stage_scripted_press_reports_failure(tmp_path: Path, bag: Path, press: tuple[str, ...],
                                                  topics: tuple[str, ...], message: str) -> None:
    result = tmp_path / 'result'
    result.mkdir()
    proc = _run_imu_gui(bag, result, _aprilgrid(tmp_path), press, topics)
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert message in proc.stderr, proc.stderr[-2000:]


def test_imu_stage_optimize_needs_init_opt(tmp_path: Path, bag: Path) -> None:
    """optimizeWithParam calls an optimisation that was never set up converged; a script must not."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    proc = _run_imu_gui(bag, result, grid, ('load_dataset', 'optimize'), BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'optimisation not set up' in proc.stderr


def test_imu_stage_init_opt_needs_imu_samples(tmp_path: Path, bag: Path, frames) -> None:
    """The IMU rate read gyro samples 0 to 100 unchecked: past the end of a short bag, or of an empty list."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    press = ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_opt')
    no_imu = _write_bag(tmp_path / 'no_imu', frames, imu=False)
    proc = _run_imu_gui(no_imu, result, grid, press, BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'needs at least two IMU samples' in proc.stderr and '(0 accel, 0 gyro)' in proc.stderr
    # init_cam_imu comes before init_opt in the usual order; it read gyro sample -1 with fewer than two.
    one_imu = _write_bag(tmp_path / 'one_imu', frames, imu=False, extra_imu_ns=(s2e.FIRST_TIMESTAMP_NS,))
    for bag_path, counts in ((no_imu, '(0 accel, 0 gyro)'), (one_imu, '(1 accel, 1 gyro)')):
        proc = _run_imu_gui(bag_path, result, grid, press[:-1] + ('init_cam_imu',), BAG_TOPICS[:1])
        assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
        assert counts in proc.stderr and 'init_cam_imu not run' in proc.stderr, proc.stderr[-2000:]
    # One IMU message per frame: the rate comes from the 11 gaps there are.
    ok = _run_imu_gui(bag, result, grid, press, BAG_TOPICS[:1])
    assert ok.returncode == 0, ok.stdout[-2000:] + ok.stderr[-2000:]
    assert 'IMU dt: 0.1 freq: 10\n' in ok.stdout, ok.stdout[-2000:]


def test_imu_stage_mocap_buttons_need_init_opt(tmp_path: Path, bag: Path, frames) -> None:
    """init_mocap without a spline tripped an assert, and save_mocap_calib saved two identity poses."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    with_mocap = _write_bag(tmp_path / 'mocap', frames, mocap=True)
    proc = _run_imu_gui(with_mocap, result, grid, ('load_dataset', 'init_mocap'), BAG_TOPICS[:1])
    assert proc.returncode == 1 and 'Initalize optimization first!' in proc.stderr, proc.stderr[-2000:]
    proc = _run_imu_gui(with_mocap, result, grid, (*IMU_SOLVE[:5], 'save_mocap_calib'), BAG_TOPICS[:1])
    assert proc.returncode == 1 and 'no Mocap calibration to save' in proc.stderr, proc.stderr[-2000:]
    # One fixed pose: no rotation to line the two frames up with.
    proc = _run_imu_gui(with_mocap, result, grid, (*IMU_SOLVE[:5], 'init_mocap'), BAG_TOPICS[:1])
    assert proc.returncode == 1 and 'does not rotate about all three axes' in proc.stderr, proc.stderr[-2000:]
    assert not (result / 'mocap_calibration.json').exists()


@pytest.mark.parametrize('stage', ['init_cam_imu', 'init_opt'])
def test_imu_stage_refuses_readings_that_are_not_finite(tmp_path: Path, bag: Path, frames, stage: str) -> None:
    """One NaN reading made the cost NaN, and the solver took the step."""
    def tamper(frame: int, topic: str, msg: Any) -> None:
        if frame == TAMPERED_FRAME and topic == BAG_IMU_TOPIC:
            msg.angular_velocity.y = float('nan')

    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    nan_bag = _write_bag(tmp_path / 'nan_imu', frames, tamper=tamper)
    proc = _run_imu_gui(nan_bag, result, grid, (*IMU_SOLVE[:3], stage), BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert f'1 IMU reading(s) are not finite; {stage} not run' in proc.stderr, proc.stderr[-2000:]


def test_imu_stage_ignores_frames_with_a_weak_pose(tmp_path: Path, bag: Path) -> None:
    """H-G1g: a frame whose pose initialisation failed entered the spline and set gravity as if it were good."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    shuffled = _write_bag(tmp_path / 'shuffled', [(f, f) for f in _shuffled_frames(6)])
    proc = _run_imu_gui(shuffled, result, grid, (*IMU_SOLVE[:3], 'init_opt'), BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'no frame has a usable initial pose' in proc.stderr, proc.stderr[-2000:]
    proc = _run_imu_gui(shuffled, result, grid, (*IMU_SOLVE[:3], 'init_cam_imu'), BAG_TOPICS[:1])
    assert proc.returncode == 1 and 'only 0 usable rotation rate pair(s)' in proc.stderr, proc.stderr[-2000:]


@pytest.mark.parametrize('key, value', [('qw', 0.5), ('fx', 0.0)])
def test_imu_stage_refuses_a_calibration_that_is_not_one(tmp_path: Path, bag: Path, key: str, value: float) -> None:
    """A hand-edited calibration.json with a scaled quaternion or no focal length was used as it was."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    calib = json.loads((result / 'calibration.json').read_text())
    target = calib['value0']['T_imu_cam'][0] if key == 'qw' else calib['value0']['intrinsics'][0]['intrinsics']
    target[key] = value
    (result / 'calibration.json').write_text(json.dumps(calib))
    proc = _run_imu_gui(bag, result, grid, ('load_dataset',), BAG_TOPICS[:1])
    assert proc.returncode == 1 and 'not a unit one' in proc.stderr, proc.stdout[-2000:] + proc.stderr[-2000:]


def test_imu_stage_filters_a_foreign_cache(tmp_path: Path, bag: Path) -> None:
    """H-G1n: cached corners and poses of a second camera were read past the end of the extrinsics."""
    grid = _aprilgrid(tmp_path)
    both, left = tmp_path / 'both', tmp_path / 'left'
    assert _run_bag(bag, both, grid, ['pinhole', 'pinhole']).returncode == 0
    assert _run_bag(bag, left, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    assert _run_imu_gui(bag, both, grid, IMU_SOLVE[:3]).returncode == 0
    assert _run_imu_gui(bag, left, grid, IMU_SOLVE[:3], BAG_TOPICS[:1]).returncode == 0
    for name in ('calib-cam-imu_detected_corners.cereal', 'calib-cam-imu_init_poses.cereal'):
        shutil.copy(both / name, left / name)
    proc = _run_imu_gui(bag, left, grid, ('load_dataset', *IMU_SOLVE[3:6]), BAG_TOPICS[:1])
    assert proc.returncode in (0, 2), proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'ignored 24 cached corner set(s) or pose(s)' in proc.stderr, proc.stderr[-2000:]


def test_imu_stage_pose_cache_that_cannot_be_written_is_an_error(tmp_path: Path, bag: Path) -> None:
    """cereal threw on a full disk and ended the program from the init_cam_poses button."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    with _in_the_way(result / 'calib-cam-imu_init_poses.cereal.tmp', 'full'):
        proc = _run_imu_gui(bag, result, grid, IMU_SOLVE[:3], BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'init_poses.cereal: Failed to write' in proc.stderr, proc.stderr[-2000:]


@pytest.mark.parametrize('content', ['', '{"value0": {"T_imu_cam": ['])
def test_imu_stage_unreadable_calibration_is_refused(tmp_path: Path, bag: Path, content: str) -> None:
    """A truncated or empty calibration.json ended the program at load_dataset."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    result.mkdir()
    (result / 'calibration.json').write_text(content)
    proc = _run_imu_gui(bag, result, grid, ('load_dataset', 'detect_corners'), BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'calibration.json cannot be read' in proc.stderr and 'Started detecting corners' not in proc.stdout


def test_imu_stage_buttons_fail_without_corners_or_poses(tmp_path: Path, bag: Path, frames) -> None:
    """detect_corners with no corner, and init_cam_poses with no pose, must report failure to a script."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    blank = np.full_like(frames[0][0], 128)
    blank_bag = _write_bag(tmp_path / 'blank', [(blank, blank)] * len(frames))
    detect = _run_imu_gui(blank_bag, result, grid, ('load_dataset', 'detect_corners'), BAG_TOPICS[:1])
    assert detect.returncode == 1, detect.stdout[-2000:] + detect.stderr[-2000:]
    assert 'detect_corners did not finish' in detect.stderr
    # The empty corner cache is stamped for this bag, so the next load uses it.
    poses = _run_imu_gui(blank_bag, result, grid, ('load_dataset', 'init_cam_poses'), BAG_TOPICS[:1])
    assert poses.returncode == 1, poses.stdout[-2000:] + poses.stderr[-2000:]
    assert 'Loaded detected corners' in poses.stdout and 'Computed 0 initial poses' in poses.stdout
    assert 'init_cam_poses did not finish' in poses.stderr


def test_imu_stage_cam_topics_refused_for_a_dataset_without_topics(tmp_path: Path, frames) -> None:
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    result = tmp_path / 'result'
    result.mkdir()
    proc = _run_imu_gui(dataset, result, _aprilgrid(tmp_path), ('load_dataset',), ('/cam',), dataset_type='euroc')
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert '--cam-topics needs a ROS 2 bag' in proc.stderr and 'load_dataset did not finish' in proc.stderr


def test_imu_stage_unconverged_optimize_stops_the_presses(tmp_path: Path, bag: Path) -> None:
    """Exit 2 from optimize must end the presses, so save_calib cannot overwrite the camera calibration."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    before = (result / 'calibration.json').read_bytes()
    # The bag's IMU says the camera stands still while the poses move; with tiny noise values the solve
    # cannot settle.
    press = ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_cam_imu', 'init_opt', 'optimize', 'save_calib')
    proc = _run_imu_gui(bag, result, grid, press, BAG_TOPICS[:1], ('--accel-noise-std', '1e-6', '--gyro-noise-std', '1e-6'))
    assert proc.returncode == 2, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'optimize did not converge' in proc.stderr and 'Saved calibration' not in proc.stdout
    assert (result / 'calibration.json').read_bytes() == before


def test_imu_stage_saves_the_default_noise_values(tmp_path: Path, bag: Path) -> None:
    """Without noise flags the saved calibration carries the BNO086 defaults."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    press = ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_cam_imu', 'init_opt', 'optimize', 'save_calib')
    proc = _run_imu_gui(bag, result, grid, press, BAG_TOPICS[:1])
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    calib = json.loads((result / 'calibration.json').read_text())['value0']
    expected = {'accel_noise_std': 0.02, 'gyro_noise_std': 0.0005, 'accel_bias_std': 0.001, 'gyro_bias_std': 0.0001}
    assert {key: calib[key] for key in expected} == {key: [value] * 3 for key, value in expected.items()}


@pytest.mark.skipif(os.geteuid() == 0, reason='root can write a read-only file')
def test_imu_stage_save_calib_reports_failure(tmp_path: Path, bag: Path) -> None:
    """save_calib before init_opt is refused, and one that cannot write leaves calibration.json byte for byte."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    early = _run_imu_gui(bag, result, grid, ('load_dataset', 'save_calib'), BAG_TOPICS[:1])
    assert early.returncode == 1, early.stdout[-2000:] + early.stderr[-2000:]
    assert 'nothing to save' in early.stderr and 'Saved calibration' not in early.stdout

    press = ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_cam_imu', 'init_opt', 'optimize', 'save_calib')
    good = _run_imu_gui(bag, result, grid, press, BAG_TOPICS[:1], ('--output-format', 'yaml'))
    assert good.returncode == 0, good.stdout[-2000:] + good.stderr[-2000:]
    offset = json.loads((result / 'calibration.json').read_text())['value0']['cam_time_offset_ns']
    assert re.search(rf'^\s*cam_time_offset_ns: {offset}$', (result / 'calibration.yaml').read_text(), re.M)
    (result / 'calibration.yaml').unlink()

    before = (result / 'calibration.json').read_bytes()
    status, runs = (result / 'run_status_imu.json').read_bytes(), _runs(result)
    for block, extra, message in _blocked_saves(result):
        with block:
            proc = _run_imu_gui(bag, result, grid, press, BAG_TOPICS[:1], extra)
            assert proc.returncode == 1, message + proc.stdout[-2000:] + proc.stderr[-2000:]
            assert message in proc.stderr and 'Saved calibration' not in proc.stdout, proc.stderr[-2000:]
            # What was there is the result the solve started from; losing it means calibrating again.
            assert (result / 'calibration.json').read_bytes() == before, message
            assert not (result / 'calibration.json.tmp').exists(), message
            assert (result / 'run_status_imu.json').read_bytes() == status and _runs(result) == runs, message
            if not message.endswith('stopped short'):
                assert 'Current error' not in proc.stdout, message + ' was found only after the solve'


def test_imu_stage_refuses_a_stray_timestamp(tmp_path: Path, bag: Path, frames) -> None:
    """One IMU message stamped far from the rest asked the spline for more knots than an int holds."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    # 2e4 s after the frames: 2 million knots at 10 ms, over the limit but cheap if the check is missing.
    stray = _write_bag(tmp_path / 'stray', frames, extra_imu_ns=(s2e.FIRST_TIMESTAMP_NS + 2 * 10**13,))
    press = ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_opt')
    proc = _run_imu_gui(stray, result, grid, press, BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'too long for the spline' in proc.stderr and 'Initialized optimization' not in proc.stdout


@pytest.mark.parametrize('flag', ['--accel-noise-std', '--gyro-noise-std', '--accel-bias-std', '--gyro-bias-std'])
@pytest.mark.parametrize('value', ['0', '-0.01', 'nan', 'inf'])
def test_imu_stage_noise_values_must_be_positive_and_finite(tmp_path: Path, flag: str, value: str) -> None:
    """Zero or inf switched the IMU terms off or made them infinite with no message."""
    cmd = [str(IMU_BINARY), '--dataset-path', str(tmp_path), '--dataset-type', 'bag2', '--aprilgrid',
           str(_aprilgrid(tmp_path)), '--result-path', str(tmp_path), '--gui-quit', flag, value]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=60,
                          env=_no_window_env())
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'must be finite and above 0' in proc.stderr


def test_imu_stage_bag_that_cannot_be_opened_is_refused(tmp_path: Path) -> None:
    broken = tmp_path / 'broken.mcap'
    broken.write_bytes(b'not a bag')
    result = tmp_path / 'result'
    result.mkdir()
    proc = _run_imu_gui(broken, result, _aprilgrid(tmp_path), ('load_dataset', 'detect_corners'))
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'dataset could not be read' in proc.stderr and 'Started detecting corners' not in proc.stdout


def test_imu_stage_bag_without_image_messages_is_refused(tmp_path: Path, bag: Path, frames) -> None:
    """A bag whose image topic holds no message read as a dataset with no frames; the slider and plots read frame 0."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    empty = _write_bag(tmp_path / 'no_images', frames, images=False)
    proc = _run_imu_gui(empty, result, grid, ('load_dataset', 'detect_corners'), BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    # The bag was read and the topic found; only the frames are missing.
    assert 'Total images indexed: 0' in proc.stdout and f'cam_topics: {BAG_TOPICS[0]}' in proc.stdout
    assert 'has no images' in proc.stderr and 'Started detecting corners' not in proc.stdout


def test_imu_stage_cache_of_another_topic_is_not_used(tmp_path: Path, bag: Path) -> None:
    """Both topics have the same camera and frame counts; cam_a's corners were solved with cam_b's intrinsics."""
    grid = _aprilgrid(tmp_path)
    first, second = tmp_path / 'a', tmp_path / 'b'
    press = ('load_dataset', 'detect_corners', 'init_cam_poses')
    for result, topic in ((first, BAG_TOPICS[0]), (second, BAG_TOPICS[1])):
        assert _run_bag(bag, result, grid, ['pinhole'], (topic,)).returncode == 0
    assert _run_imu_gui(bag, first, grid, press, BAG_TOPICS[:1]).returncode == 0
    again = _run_imu_gui(bag, first, grid, ('load_dataset',), BAG_TOPICS[:1])
    assert again.returncode == 0 and 'Loaded detected corners' in again.stdout and 'Loaded initial poses' in again.stdout

    for cache in first.glob('calib-cam-imu_*'):
        shutil.copy(cache, second / cache.name)
    other = _run_imu_gui(bag, second, grid, ('load_dataset', 'init_cam_poses'), BAG_TOPICS[1:])
    assert other.returncode == 1, other.stdout[-2000:] + other.stderr[-2000:]
    assert 'No corner or pose cache for this dataset' in other.stdout and 'Loaded detected corners' not in other.stdout
    assert 'No corners detected' in other.stderr

    # A cache without a stamp, as an older version wrote it, is not used either.
    (first / 'calib-cam-imu_dataset_stamp.txt').unlink()
    old = _run_imu_gui(bag, first, grid, ('load_dataset',), BAG_TOPICS[:1])
    assert old.returncode == 0 and 'Loaded detected corners' not in old.stdout
    # New corners take the poses made from the old ones off the disk.
    assert _run_imu_gui(bag, first, grid, ('load_dataset', 'detect_corners'), BAG_TOPICS[:1]).returncode == 0
    assert not (first / 'calib-cam-imu_init_poses.cereal').exists()
    assert (first / 'calib-cam-imu_dataset_stamp.txt').is_file()


def test_imu_stage_truncated_cache_is_dropped(tmp_path: Path, bag: Path) -> None:
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    assert _run_imu_gui(bag, result, grid, ('load_dataset', 'detect_corners'), BAG_TOPICS[:1]).returncode == 0
    cache = result / 'calib-cam-imu_detected_corners.cereal'
    cache.write_bytes(cache.read_bytes()[:40])
    proc = _run_imu_gui(bag, result, grid, ('load_dataset', 'init_cam_poses'), BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'cannot be read' in proc.stderr and 'No corners detected' in proc.stderr

    press = ('load_dataset', 'detect_corners', 'init_cam_poses')
    assert _run_imu_gui(bag, result, grid, press, BAG_TOPICS[:1]).returncode == 0
    poses = result / 'calib-cam-imu_init_poses.cereal'
    poses.write_bytes(poses.read_bytes()[:40])
    proc = _run_imu_gui(bag, result, grid, ('load_dataset', 'init_cam_imu'), BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'cannot be read' in proc.stderr and 'Initialize camera poses first' in proc.stderr


MOTION_SECONDS, MOTION_FRAME_HZ, MOTION_IMU_HZ = 12.0, 10, 200
MOTION_GRAVITY = np.array([0.0, 0.0, 9.81])


def _motion_pose(t: float) -> tuple[np.ndarray, np.ndarray]:
    """Board-to-camera pose on a smooth path that turns about and moves along every axis."""
    R = _rot(np.pi + 0.30 * np.sin(1.9 * t), 0.30 * np.sin(1.3 * t + 0.7), 0.25 * np.sin(1.6 * t + 0.3))
    t_vec = -R @ np.array([0.33, 0.33, 0.0]) + np.array(
        [0.05 * np.sin(2.3 * t), 0.04 * np.sin(1.7 * t + 1.0), 1.15 + 0.12 * np.sin(2.1 * t + 0.5)])
    return R, t_vec


def _camera_in_board(t: float) -> tuple[np.ndarray, np.ndarray]:
    R, t_vec = _motion_pose(t)
    return R.T, -R.T @ t_vec


def _imu_in_board(t: float, imu_in_camera: tuple[np.ndarray, np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    R, p = _camera_in_board(t)
    return R @ imu_in_camera[0], p + R @ imu_in_camera[1]


def _imu_sample(t: float, imu_in_camera: tuple[np.ndarray, np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    """Gyro and accelerometer readings of an IMU at a pose fixed in the camera frame, by central differences."""
    h = 1e-3
    R, p = _imu_in_board(t, imu_in_camera)
    R_next, p_next = _imu_in_board(t + h, imu_in_camera)
    R_prev, p_prev = _imu_in_board(t - h, imu_in_camera)
    skew = R.T @ (R_next - R_prev) / (2 * h)
    gyro = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
    accel = R.T @ ((p_next - 2 * p + p_prev) / h**2 + MOTION_GRAVITY)
    return gyro, accel


IMU_AT_CAMERA = (np.eye(3), np.zeros(3))


def _write_motion_bag(path: Path, imu_in_camera: tuple[np.ndarray, np.ndarray] = IMU_AT_CAMERA,
                      image_late_ns: int = 0, imu_skip: int = 0, frame_hz: int = MOTION_FRAME_HZ,
                      imu_noise: float = 1.0, imu_gap: range = range(0), still_imu: bool = False) -> Path:
    """One camera moving smoothly in front of the board, with the IMU readings that motion gives.

    still_imu adds a second IMU topic whose gyro reads zero, with half the samples: the camera-IMU step cannot use it.

    The motion capture topic holds the camera's own pose in the board frame at every fifth IMU stamp, one of
    them with a quaternion of zeros. image_late_ns is added to every image stamp, so the time offset to find is
    its negative. The first imu_skip IMU samples are left out, so the images start before the IMU, and so are
    the samples whose index is in imu_gap. imu_noise scales the noise of the readings.
    """
    rosbag2_py = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import serialize_message
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import Image, Imu

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    topics = [(BAG_TOPICS[0], 'sensor_msgs/msg/Image'), (BAG_IMU_TOPIC, 'sensor_msgs/msg/Imu'),
              (BAG_MOCAP_TOPIC, 'geometry_msgs/msg/TransformStamped')]
    if still_imu:
        topics.insert(0, (BAG_STILL_IMU_TOPIC, 'sensor_msgs/msg/Imu'))
    for i, (name, msg_type) in enumerate(topics):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=msg_type, serialization_format='cdr'))
    tex = _board_texture()
    noise = np.random.default_rng(3)
    start_ns = s2e.FIRST_TIMESTAMP_NS
    frame_every = MOTION_IMU_HZ // frame_hz
    frames_written = 0
    for k in range(int(MOTION_SECONDS * MOTION_IMU_HZ)):
        t = k / MOTION_IMU_HZ
        t_ns = start_ns + k * (10**9 // MOTION_IMU_HZ)
        gyro, accel = _imu_sample(t, imu_in_camera)
        # Sensor noise: without it the solver's increment test fires and the cost test is never needed.
        gyro = gyro + noise.normal(0, 0.003 * imu_noise, 3)
        accel = accel + noise.normal(0, 0.05 * imu_noise, 3)
        imu = Imu()
        imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(t_ns, 10**9)
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = (float(v) for v in gyro)
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = (float(v) for v in accel)
        if k >= imu_skip and k not in imu_gap:
            writer.write(BAG_IMU_TOPIC, serialize_message(imu), t_ns)
        if still_imu and k % 2 == 0:
            imu.angular_velocity.x = imu.angular_velocity.y = imu.angular_velocity.z = 0.0
            writer.write(BAG_STILL_IMU_TOPIC, serialize_message(imu), t_ns)
        if k % 5 == 0:
            R, p = _camera_in_board(t)
            rvec = cv2.Rodrigues(R)[0].ravel()
            angle = float(np.linalg.norm(rvec))
            axis = rvec / angle
            pose = TransformStamped()
            pose.header.stamp = imu.header.stamp
            q = pose.transform.rotation
            q.x, q.y, q.z = (float(v) for v in axis * np.sin(angle / 2))
            q.w = float(np.cos(angle / 2))
            if k == 50:
                q.x = q.y = q.z = q.w = 0.0   # the tracker lost its target
            move = pose.transform.translation
            move.x, move.y, move.z = (float(v) for v in p)
            writer.write(BAG_MOCAP_TOPIC, serialize_message(pose), t_ns)
        img = _render(tex, *_motion_pose(t)) if k % frame_every == 0 else None
        if img is not None:
            msg = Image()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t_ns + image_late_ns, 10**9)
            msg.height, msg.width = img.shape
            msg.encoding, msg.step = 'mono8', img.shape[1]
            msg.data = img.tobytes()
            writer.write(BAG_TOPICS[0], serialize_message(msg), t_ns + image_late_ns)
            frames_written += 1
    del writer
    assert frames_written >= 100, f'only {frames_written} frames fit in the image'
    return path


@pytest.fixture(scope='module')
def motion_bag(tmp_path_factory) -> Path:
    return _write_motion_bag(tmp_path_factory.mktemp('motion') / 'cam_imu')


# As on the OAK rig: the IMU sits 4 to 5 cm from the camera, the images come at 20 Hz and the first one more than
# 50 ms before the first IMU sample. The second image then falls before the IMU too, which is what stalled the
# solve; at 10 Hz none does. 3.3 ms is off the 10 ms spline knots.
IMAGE_LATE_NS = 3_300_000
IMU_IN_CAMERA = (_rot(0.05, -0.04, 1.5), np.array([0.052, 0.011, -0.042]))


def _late_image_bag(path: Path, imu_noise: float, imu_gap: range = range(0)) -> Path:
    """The images start 56.7 ms before the IMU, and each is stamped 3.3 ms late."""
    return _write_motion_bag(path, IMU_IN_CAMERA, IMAGE_LATE_NS, imu_skip=12, frame_hz=20, imu_noise=imu_noise,
                             imu_gap=imu_gap)


IMU_SOLVE = ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_cam_imu', 'init_opt', 'optimize', 'save_calib')


def test_imu_stage_solves_a_moving_camera_and_reports_convergence(tmp_path: Path, motion_bag: Path) -> None:
    """H-G4f: the solve stalled near 100 px and never reported convergence; the IMU here sits in the camera frame."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(motion_bag, result, grid, ['pinhole']).returncode == 0
    proc = _run_imu_gui(motion_bag, result, grid, IMU_SOLVE)
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'Optimization Converged !!' in proc.stdout
    assert proc.stdout.count('Current error') < 100
    pose = json.loads((result / 'calibration.json').read_text())['value0']['T_imu_cam'][0]
    assert max(abs(pose[k]) for k in ('px', 'py', 'pz')) < 0.01, pose
    assert max(abs(pose[k]) for k in ('qx', 'qy', 'qz')) < 0.01, pose


def test_imu_stage_keeps_a_four_term_result_four_term(tmp_path: Path, motion_bag: Path) -> None:
    """With opt_intr ticked the IMU step freed k3 to k6 of a four-term result; its intrinsics now come back as given."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    camera = _run_bag(motion_bag, result, grid, ['pinhole-radtan8'], extra=('--radtan8-terms', '4'))
    assert camera.returncode == 0, camera.stdout[-2000:] + camera.stderr[-2000:]
    (before,) = _intrinsics(result)
    assert all(before[k] == 0.0 for k in ('k3', 'k4', 'k5', 'k6')), before
    proc = _run_imu_gui(motion_bag, result, grid, IMU_SOLVE, extra=('--opt-intr',))
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert _intrinsics(result) == [before]
    # Said once, although optimize steps many times.
    assert proc.stderr.count('WARNING: opt_intr switched off') == 1, proc.stderr[-2000:]
    assert proc.stdout.count('Current error') > 1


def test_yaml_output_holds_the_same_values_as_the_json(tmp_path: Path, motion_bag: Path) -> None:
    """Both steps write every calibration.json field into calibration.yaml, value for value, with comments."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    camera = _run_bag(motion_bag, result, grid, ['pinhole-radtan8'], extra=('--output-format', 'yaml'))
    assert camera.returncode == 0, camera.stdout[-2000:] + camera.stderr[-2000:]
    for step in ('camera', 'imu'):
        if step == 'imu':
            proc = _run_imu_gui(motion_bag, result, grid, IMU_SOLVE, extra=('--output-format', 'yaml'))
            assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
        from_json = json.loads((result / 'calibration.json').read_text())['value0']
        text = (result / 'calibration.yaml').read_text()
        assert yaml.safe_load(text) == from_json, step
        assert text.count('#') > 10, 'the YAML lost its comments'


def test_yaml_output_holds_the_vignette_as_the_json_does(tmp_path: Path, frames) -> None:
    """calibration.yaml holds the vignette in the layout of calibration.json."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    proc = _run_gui(dataset, tmp_path / 'out', grid, ['pinhole-radtan8'], ('run_all', 'compute_vign', 'save_calib'),
                    ('--output-format', 'yaml'))
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    from_json = json.loads((tmp_path / 'out' / 'calibration.json').read_text())['value0']
    assert len(from_json['vignette']) == 1 and len(from_json['vignette'][0]['value2']) > 1
    assert yaml.safe_load((tmp_path / 'out' / 'calibration.yaml').read_text()) == from_json


def _corner_counts(proc: subprocess.CompletedProcess[str]) -> set[str]:
    return set(re.findall(r'num[ _]points (\d+)', proc.stdout))


def _camera_stage(bag_path: Path, tmp_path: Path, offset_ns: int) -> tuple[Path, Path]:
    """Camera stage of a one-camera bag, then offset_ns written into its calibration.json."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag_path, result, grid, ['pinhole']).returncode == 0
    calib = json.loads((result / 'calibration.json').read_text())
    calib['value0']['cam_time_offset_ns'] = offset_ns
    (result / 'calibration.json').write_text(json.dumps(calib))
    return grid, result


def test_ram_estimate_follows_saved_corners_and_the_thread_count(tmp_path: Path, frames) -> None:
    """A run on saved corners was charged for detection; the thread count must not change the result; and a corner
    cache that cannot be read is detected again."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    env = dict(os.environ, BASALT_CALIB_DETECT_THREADS='1')
    cmd = lambda result: [str(BINARY), '--no-gui', '--dataset-path', str(dataset), '--dataset-type', 'euroc',  # noqa: E731
                          '--aprilgrid', str(grid), '--result-path', str(result), '--cam-types', 'pinhole']
    one = subprocess.run(cmd(tmp_path / 'one'), capture_output=True, text=True, timeout=600, env=env)
    assert one.returncode == 0 and 'Detecting corners using 1 threads' in one.stdout, one.stdout[-2000:] + one.stderr[-2000:]
    assert 'with saved corners' not in one.stdout
    two = dict(os.environ, BASALT_CALIB_DETECT_THREADS='2')
    usual = subprocess.run(cmd(tmp_path / 'usual'), capture_output=True, text=True, timeout=600, env=two)
    assert usual.returncode == 0 and 'Detecting corners using 2 threads' in usual.stdout, usual.stdout[-2000:]
    assert (tmp_path / 'one' / 'calibration.json').read_bytes() == (tmp_path / 'usual' / 'calibration.json').read_bytes()
    again = subprocess.run(cmd(tmp_path / 'one'), capture_output=True, text=True, timeout=600, env=env)
    assert again.returncode == 0 and 'with saved corners' in again.stdout and 'Detecting corners' not in again.stdout, again.stdout[:2000]
    need = lambda out: float(re.search(r'RAM: this run needs about ([0-9.]+) GB', out).group(1))  # noqa: E731
    assert need(again.stdout) <= need(one.stdout)
    # The cache file is there but cannot be read: the corners are detected again, on the threads asked for.
    cache = tmp_path / 'one' / 'calib-cam_detected_corners.cereal'
    cache.write_bytes(cache.read_bytes()[:100])
    cut = subprocess.run(cmd(tmp_path / 'one'), capture_output=True, text=True, timeout=600, env=env)
    assert cut.returncode == 0 and 'Detecting corners using 1 threads' in cut.stdout, cut.stdout[-2000:] + cut.stderr[-2000:]
    bad = subprocess.run(cmd(tmp_path / 'bad'), capture_output=True, text=True, timeout=600,
                         env=dict(os.environ, BASALT_CALIB_DETECT_THREADS='3x'))
    assert bad.returncode == 0 and "BASALT_CALIB_DETECT_THREADS='3x' is not a whole number" in bad.stderr, bad.stderr[-2000:]


def test_with_imu_runs_both_steps_as_the_two_commands_do(tmp_path: Path) -> None:
    """--with-imu saved a camera-IMU result whose camera time offset was never solved."""
    late = _late_image_bag(tmp_path / 'late', imu_noise=1.0)
    grid = _aprilgrid(tmp_path)
    one, two = tmp_path / 'one', tmp_path / 'two'
    proc = _run_bag(late, one, grid, ['pinhole'], extra=('--with-imu',))
    assert proc.returncode == 0 and 'Camera-IMU step (--with-imu)' in proc.stdout, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert _run_bag(late, two, grid, ['pinhole']).returncode == 0
    assert _run_imu_gui(late, two, grid, ('run_all',)).returncode == 0
    a, b = (json.loads((r / 'calibration.json').read_text())['value0'] for r in (one, two))
    assert abs(a['cam_time_offset_ns'] + IMAGE_LATE_NS) < 0.5e6, a['cam_time_offset_ns']
    assert abs(a['cam_time_offset_ns'] - b['cam_time_offset_ns']) < 1000
    for key in ('px', 'py', 'pz', 'qx', 'qy', 'qz', 'qw'):
        assert a['T_imu_cam'][0][key] == pytest.approx(b['T_imu_cam'][0][key], abs=1e-6), key
    assert json.loads((one / 'run_status_imu.json').read_text())['converged']
    # Refused before anything is read.
    bad = _run_bag(late, tmp_path / 'bad', grid, ['pinhole'], extra=('--with-imu', '--gyro-noise-std', '0'))
    assert bad.returncode == 1 and 'must be finite and above 0' in bad.stderr and not (tmp_path / 'bad').exists(), bad.stderr[-2000:]


def test_imu_topic_of_a_bag_with_two_imus_is_the_one_asked_for(tmp_path: Path) -> None:
    """The reader took the first IMU topic of a bag and gave no way to choose another."""
    bag = _write_motion_bag(tmp_path / 'two_imus', still_imu=True)
    grid, result = _camera_stage(bag, tmp_path, 0)
    press = ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_cam_imu', 'init_opt', 'optimize', 'save_calib')
    still = _run_imu_gui(bag, result, grid, press, extra=('--imu-topic', BAG_STILL_IMU_TOPIC))
    assert still.returncode == 1 and f'imu_topic: {BAG_STILL_IMU_TOPIC}' in still.stdout, still.stdout[-2000:] + still.stderr[-2000:]
    assert 'camera-IMU rotation not initialised' in still.stderr, still.stderr[-2000:]
    assert not (result / 'run_status_imu.json').exists()
    good = _run_imu_gui(bag, result, grid, press, extra=('--imu-topic', BAG_IMU_TOPIC))
    assert good.returncode == 0 and f'imu_topic: {BAG_IMU_TOPIC}' in good.stdout, good.stdout[-2000:] + good.stderr[-2000:]
    assert 'NOTE: this bag has' not in good.stdout
    assert json.loads((result / 'run_status_imu.json').read_text())['imu_topic'] == BAG_IMU_TOPIC
    wrong = _run_imu_gui(bag, result, grid, ('load_dataset',), extra=('--imu-topic', BAG_TOPICS[0]))
    assert wrong.returncode == 1 and 'is not an IMU topic of this bag' in wrong.stderr, wrong.stderr[-2000:]
    assert BAG_IMU_TOPIC in wrong.stderr and BAG_STILL_IMU_TOPIC in wrong.stderr
    unasked = _run_imu_gui(bag, result, grid, ('load_dataset',))
    assert 'NOTE: this bag has 2 IMU topics' in unasked.stdout and '--imu-topic' in unasked.stdout, unasked.stdout[-2000:]
    # A dataset type without topics cannot take the option.
    stills = _run(_mono_dataset(tmp_path, [f[0] for f in _render_set(3)]), tmp_path / 'stills', grid, ['pinhole'],
                  extra=('--imu-topic', BAG_IMU_TOPIC))
    assert stills.returncode == 1 and '--imu-topic needs a ROS 2 bag' in stills.stderr, stills.stderr[-2000:]


def test_imu_stage_converges_when_images_start_before_the_imu(tmp_path: Path) -> None:
    """The first spline knots had no IMU data, and the true offset moved the first frame off the spline."""
    late = _late_image_bag(tmp_path / 'late', imu_noise=1.0)   # at a tenth of the noise it did not stall
    grid, result = _camera_stage(late, tmp_path, -IMAGE_LATE_NS)
    proc = _run_imu_gui(late, result, grid, IMU_SOLVE, extra=('--no-opt-cam-time-offset',))
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert len(_corner_counts(proc)) == 1, f'frames left the spline during the solve: {_corner_counts(proc)}'
    assert 'Solving again' not in proc.stdout
    assert json.loads((result / 'calibration.json').read_text())['value0']['cam_time_offset_ns'] == -IMAGE_LATE_NS


def test_imu_stage_solves_the_imu_scale_only_when_asked(tmp_path: Path) -> None:
    """The scale and misalignment terms could not be solved at all: no flag reached opt_imu_scale."""
    late = _late_image_bag(tmp_path / 'late', imu_noise=0.1)
    scale: dict[str, list[float]] = {}
    for name, extra in (('off', ()), ('on', ('--opt-imu-scale',))):
        (tmp_path / name).mkdir()
        grid, result = _camera_stage(late, tmp_path / name, 0)
        proc = _run_imu_gui(late, result, grid, IMU_SOLVE, extra=extra)
        assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
        assert ('and the IMU scale free' in proc.stdout) == (name == 'on')
        value = json.loads((result / 'calibration.json').read_text())['value0']
        scale[name] = [*value['calib_accel_bias'][3:], *value['calib_gyro_bias'][3:]]
        status = json.loads((result / 'run_status_imu.json').read_text())
        assert status.get('imu_scale_solved', False) == (name == 'on'), status
    assert all(v == 0 for v in scale['off']), scale['off']
    # The bag's IMU has no scale error, so the solved terms are small but no longer exactly zero.
    assert any(v != 0 for v in scale['on']) and max(abs(v) for v in scale['on']) < 0.02, scale['on']


def test_imu_stage_recovers_the_time_offset_and_the_extrinsic(tmp_path: Path) -> None:
    """H-I2: from an offset of 0 and a translation of zero, to 0.5 ms, 2 mm and 0.1 deg, with the default options.

    At the full IMU noise 12 s of this motion cannot place the IMU to 2 mm, whatever the solver: three seeds gave 3 to
    18 mm, against 0.9 to 1.9 mm at a tenth of it.
    """
    late = _late_image_bag(tmp_path / 'late', imu_noise=0.1)
    grid, result = _camera_stage(late, tmp_path, 0)
    proc = _run_imu_gui(late, result, grid, IMU_SOLVE)
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert proc.stdout.count('Optimization Converged !!') == 2
    assert proc.stdout.count('Solving again with the camera time offset free') == 1
    assert len(_corner_counts(proc)) == 1, f'frames left the spline during the solve: {_corner_counts(proc)}'
    value = json.loads((result / 'calibration.json').read_text())['value0']
    assert abs(value['cam_time_offset_ns'] + IMAGE_LATE_NS) < 500_000, value['cam_time_offset_ns']

    pose = value['T_imu_cam'][0]
    axis = np.array([pose['qx'], pose['qy'], pose['qz']])
    half = np.arctan2(np.linalg.norm(axis), pose['qw'])
    R_imu_cam = cv2.Rodrigues(axis / np.linalg.norm(axis) * 2 * half)[0]
    imu_in_camera = -R_imu_cam.T @ np.array([pose['px'], pose['py'], pose['pz']])
    error_mm = np.linalg.norm(imu_in_camera - IMU_IN_CAMERA[1]) * 1e3
    error_deg = np.degrees(np.linalg.norm(cv2.Rodrigues(R_imu_cam @ IMU_IN_CAMERA[0])[0]))
    assert error_mm < 2 and error_deg < 0.1, (error_mm, error_deg)


def test_imu_stage_solves_across_an_imu_gap(tmp_path: Path) -> None:
    """An IMU gap of 0.3 s left spline knots that only the spline held; with the offset free they turned until the
    SO(3) log wrapped and every step was rejected. The knot rate prior holds them: both passes converge and save.

    That a stall is never taken for a settled answer is checked in the self-test (settled_answer_rule); a failed
    first pass that is not saved is checked by the tests of exit code 2.
    """
    gap = range(5 * MOTION_IMU_HZ, 5 * MOTION_IMU_HZ + 60)
    late = _late_image_bag(tmp_path / 'late', imu_noise=1.0, imu_gap=gap)
    grid, result = _camera_stage(late, tmp_path, 0)
    proc = _run_imu_gui(late, result, grid, IMU_SOLVE)
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert proc.stdout.count('Solving again with the camera time offset free') == 1, proc.stdout[-3000:]
    fixed, free = proc.stdout.split('Solving again with the camera time offset free')
    assert fixed.count('Optimization Converged !!') == 1
    assert free.count('[REJECTED]') < 200, 'the solve with the offset free stalls again'
    assert 'Saved calibration' in free
    value = json.loads((result / 'calibration.json').read_text())['value0']
    # Full IMU noise: within 1 ms of the 3.3 ms the images are late (the run without a gap, at a tenth of the
    # noise, is held to 0.5 ms).
    assert abs(value['cam_time_offset_ns'] + IMAGE_LATE_NS) < 1_000_000, value['cam_time_offset_ns']


def test_imu_stage_refuses_a_recording_without_frames_in_the_imu_time(tmp_path: Path, bag: Path, frames) -> None:
    """Frames the IMU data does not cover are left out, and a solve without any frame is refused."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    later = s2e.FIRST_TIMESTAMP_NS + 60 * 10**9
    apart = _write_bag(tmp_path / 'apart', frames, imu=False, extra_imu_ns=tuple(later + k * 10**7 for k in range(50)))
    press = ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_opt')
    proc = _run_imu_gui(apart, result, grid, press, BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert f'none of the {len(frames)} frames lies inside' in proc.stderr, proc.stderr[-2000:]
    assert 'Initialized optimization' not in proc.stdout


def test_imu_stage_time_offset_option_needs_optimize(tmp_path: Path) -> None:
    """Without a scripted optimize the option would do nothing and say nothing."""
    grid = _aprilgrid(tmp_path)
    proc = _run_imu_gui(tmp_path / 'absent', tmp_path / 'result', grid, ('load_dataset',),
                        extra=('--opt-cam-time-offset',))
    assert proc.returncode == 1 and '--opt-cam-time-offset needs optimize' in proc.stderr, proc.stderr[-2000:]


def test_imu_stage_mocap_calibration_is_found_and_saved(tmp_path: Path, motion_bag: Path) -> None:
    """H-G4j10: the marker is the camera here, so both motion capture transforms are close to identity."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(motion_bag, result, grid, ['pinhole']).returncode == 0
    proc = _run_imu_gui(motion_bag, result, grid, (*IMU_SOLVE, 'init_mocap', 'save_mocap_calib'))
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'ignored 1 mocap pose(s)' in proc.stderr, proc.stderr[-2000:]
    mocap = json.loads((result / 'mocap_calibration.json').read_text())['value0']
    for name in ('T_mocap_world', 'T_imu_marker'):
        assert max(abs(mocap[name][k]) for k in ('px', 'py', 'pz', 'qx', 'qy', 'qz')) < 0.05, mocap
    with _in_the_way(result / 'mocap_calibration.json.tmp', 'full'):
        proc = _run_imu_gui(motion_bag, result, grid, (*IMU_SOLVE[:5], 'init_mocap', 'save_mocap_calib'))
    assert proc.returncode == 1 and 'mocap_calibration.json: the write stopped short' in proc.stderr
    assert json.loads((result / 'mocap_calibration.json').read_text())['value0'] == mocap


IMU_BUTTONS = ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_cam_imu', 'init_opt', 'optimize',
               'init_mocap', 'save_calib', 'save_mocap_calib')


# Straight after load_dataset only detect_corners can run; the rest refuse with a message, exit 1.
IMU_CODE_AFTER_LOAD = {b: (0 if b in ('load_dataset', 'detect_corners') else 1) for b in IMU_BUTTONS}


@pytest.fixture(scope='module')
def motion_camera_result(tmp_path_factory, motion_bag: Path) -> Path:
    """Camera step of motion_bag, made once; each test copies it."""
    root = tmp_path_factory.mktemp('motion_camera')
    proc = _run_bag(motion_bag, root / 'result', _aprilgrid(root), ['pinhole'])
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    return root / 'result'


@pytest.mark.parametrize('button', IMU_BUTTONS)
def test_imu_gui_quit_presses_every_button_without_a_window(tmp_path: Path, motion_bag: Path,
                                                            motion_camera_result: Path, button: str) -> None:
    """Each button, straight after load_dataset and after a converged solve, runs with no window and no display."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    shutil.copytree(motion_camera_result, result)
    alone = _run_imu_gui(motion_bag, result, grid, ('load_dataset', button))
    assert alone.returncode == IMU_CODE_AFTER_LOAD[button], alone.stdout[-2000:] + alone.stderr[-2000:]
    assert IMU_CODE_AFTER_LOAD[button] == 0 or 'ERROR: ' in alone.stderr, alone.stderr[-2000:]
    after = _run_imu_gui(motion_bag, result, grid, (*IMU_SOLVE[:6], button))
    # save_mocap_calib needs init_mocap first; every other button works after a solve.
    assert after.returncode == (1 if button == 'save_mocap_calib' else 0), after.stdout[-2000:] + after.stderr[-2000:]
    assert 'Optimization Converged !!' in after.stdout


def test_imu_stage_second_load_needs_a_new_init_opt(tmp_path: Path, motion_bag: Path) -> None:
    """A second load_dataset replaced the calibration under a solver that still pointed at the old one."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(motion_bag, result, grid, ['pinhole']).returncode == 0
    proc = _run_imu_gui(motion_bag, result, grid, (*IMU_SOLVE[:5], 'load_dataset', 'optimize', 'save_calib'))
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'optimisation not set up' in proc.stderr and 'Saved calibration' not in proc.stdout


def test_imu_stage_corner_cache_that_cannot_be_written_is_an_error(tmp_path: Path, bag: Path) -> None:
    """A full disk during detect_corners ended the program; now the press fails and no stamp is left."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    (result / 'calib-cam-imu_detected_corners.cereal').symlink_to('/dev/full')
    proc = _run_imu_gui(bag, result, grid, ('load_dataset', 'detect_corners', 'init_cam_poses'), BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'cannot write the corner cache or its stamp' in proc.stderr
    assert not (result / 'calib-cam-imu_dataset_stamp.txt').exists() and 'Started initial camera pose' not in proc.stdout


def test_imu_stage_refuses_the_calibration_of_another_topic(tmp_path: Path, bag: Path) -> None:
    """A failed run for cam_b keeps the calibration of cam_a, which was then used for cam_b's images."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    other = _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[1:])
    assert other.returncode == 1 and (result / 'calibration.json').exists(), other.stderr[-2000:]
    proc = _run_imu_gui(bag, result, grid, ('load_dataset',), BAG_TOPICS[1:])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert f'was made with --cam-topics {BAG_TOPICS[0]}' in proc.stderr, proc.stderr[-2000:]

    # Detecting cam_b's corners changes the dataset stamp, not whose calibration this is.
    gui = _run_gui(bag, result, grid, ['pinhole'], ('load_dataset', 'detect_corners'),
                   ('--cam-topics', BAG_TOPICS[1]), 'bag2')
    assert gui.returncode == 0, gui.stdout[-2000:] + gui.stderr[-2000:]
    for topic, code in ((BAG_TOPICS[1], 1), (BAG_TOPICS[0], 0)):
        proc = _run_imu_gui(bag, result, grid, ('load_dataset',), (topic,))
        assert proc.returncode == code, topic + proc.stdout[-2000:] + proc.stderr[-2000:]
    # A result made without the option leaves no record behind.
    fresh = _run_bag(bag, tmp_path / 'both', grid, ['pinhole', 'pinhole'])
    assert fresh.returncode == 0 and not (tmp_path / 'both' / 'calibration_cam_topics.txt').exists()


def test_gui_save_calib_keeps_the_calibration_of_another_topic(tmp_path: Path, bag: Path) -> None:
    """H-G4l1: load_dataset then save_calib for cam_b saved cam_a's calibration and recorded it as cam_b's."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    files = [result / 'calibration.json', result / 'calibration_cam_topics.txt']
    before = [f.read_bytes() for f in files]
    press = ('load_dataset', 'save_calib')
    for topics in (('--cam-topics', BAG_TOPICS[1]), ('--cam-topics', BAG_TOPICS[0])):
        gui = _run_gui(bag, result, grid, ['pinhole'], press, topics, 'bag2')
        wrong = topics[1] != BAG_TOPICS[0]
        assert gui.returncode == int(wrong), gui.stdout[-2000:] + gui.stderr[-2000:]
        assert (f'was made with --cam-topics {BAG_TOPICS[0]}' in gui.stderr) == wrong, gui.stderr[-2000:]
        assert ('no finite calibration to save' in gui.stderr) == wrong, gui.stderr[-2000:]
        assert [f.read_bytes() for f in files] == before


def test_gui_save_calib_records_topics_only_for_new_intrinsics(tmp_path: Path, bag: Path) -> None:
    """A calibration loaded without a record was saved as made with the topics in use, here in the wrong order."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    record = result / 'calibration_cam_topics.txt'
    assert _run_bag(bag, result, grid, ['pinhole', 'pinhole']).returncode == 0
    before = (result / 'calibration.json').read_bytes()
    swapped = ('--cam-topics', *BAG_TOPICS[::-1])
    gui = _run_gui(bag, result, grid, ['pinhole'] * 2, ('load_dataset', 'save_calib'), swapped, 'bag2')
    assert gui.returncode == 0, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert not record.exists() and (result / 'calibration.json').read_bytes() == before

    solve = ('init_cam_poses', 'init_cam_extr', 'init_opt', 'optimize', 'save_calib')
    for start, recorded in ((('load_dataset', 'detect_corners'), False),
                            (('load_dataset', 'detect_corners', 'init_cam_intr'), True)):
        gui = _run_gui(bag, result, grid, ['pinhole'] * 2, (*start, *solve), swapped, 'bag2')
        assert gui.returncode == 0, gui.stdout[-2000:] + gui.stderr[-2000:]
        assert record.exists() == recorded, start
    assert record.read_text().split() == list(BAG_TOPICS[::-1])


@pytest.mark.parametrize('gui', [False, True])
def test_topic_record_that_cannot_be_replaced_keeps_the_earlier_result(tmp_path: Path, bag: Path, gui: bool) -> None:
    """H-G4l2: the new calibration.json was in place before its topic record failed. Now neither is."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    record = result / 'calibration_cam_topics.txt'
    record.unlink()
    (record / 'in_the_way').mkdir(parents=True)   # a folder that is not empty can be neither replaced nor removed
    (result / 'calibration.json').write_text('from the earlier run')
    before = _result_files(result)
    if gui:
        proc = _run_gui(bag, result, grid, ['pinhole'], ('run_all',), ('--cam-topics', BAG_TOPICS[0]), 'bag2')
    else:
        proc = _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1])
    assert proc.returncode == 1 and f'cannot write {record}' in proc.stderr, proc.stderr[-2000:]
    assert 'were kept' in proc.stderr and 'Saved calibration' not in proc.stdout, proc.stderr[-2000:]
    assert _result_files(result) == before and len(_runs(result)) == 1


def _loaded_from(proc: subprocess.CompletedProcess[str]) -> str:
    return re.search(r'Loaded calibration from: (.*)', proc.stdout).group(1)


def test_imu_runs_start_from_the_camera_run(tmp_path: Path) -> None:
    """H-G7o: the camera-IMU step replaced the camera result, and a second one started from the first one's."""
    late = _late_image_bag(tmp_path / 'late', imu_noise=0.1)   # the solve moves cam_time_offset_ns away from 0
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'a "quoted" result'   # run_status_imu.json holds this path
    assert _run_bag(late, result, grid, ['pinhole']).returncode == 0
    camera = _runs(result)[0]
    kept = _result_files(camera)
    status = (result / 'run_status.json').read_bytes()

    for _ in range(2):
        proc = _run_imu_gui(late, result, grid, IMU_SOLVE)
        assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
        assert _loaded_from(proc) == str(camera / 'calibration.json')
        imu = json.loads((result / 'run_status_imu.json').read_text())
        assert imu['converged'] is True and abs(imu['gravity_m_s2'] - 9.81) < 0.15, imu
        assert imu['stop_rule'] in ('increment', 'relative_cost', 'settled_answer') and imu['stop_lambda'] >= 0, imu
        assert 0 < imu['mean_px'] < 1 and imu['corners'] > 0 and imu['dataset_path'] == str(late.resolve()), imu
        assert abs(imu['cam_time_offset_ns']) > 1_000_000, 'the results do not differ from the start'
        saved = json.loads((result / 'calibration.json').read_text())['value0']
        assert imu['cam_time_offset_ns'] == saved['cam_time_offset_ns']
        assert imu['camera_calibration'] == str((camera / 'calibration.json').resolve())
        assert _result_files(_runs(result)[-1]) == {
            name: (result / name).read_bytes() for name in ('calibration.json', 'run_status_imu.json')}
    assert [run.name[14:] for run in _runs(result)] == ['_camera', '_imu', '_imu']
    assert _result_files(camera) == kept and (result / 'run_status.json').read_bytes() == status

    # The camera window starts from the same one, and puts it back with the status and report that belong to it.
    gui = _run_gui(late, result, grid, ['pinhole'], ('load_dataset', 'save_calib'), dataset_type='bag2')
    assert gui.returncode == 0 and _loaded_from(gui) == str(camera / 'calibration.json'), gui.stderr[-2000:]
    assert _result_files(result) == kept
    # A new camera result takes the status of the older camera-IMU step away, and no run is lost.
    assert _run_bag(late, result, grid, ['pinhole']).returncode == 0
    assert [run.name[14:] for run in _runs(result)] == ['_camera', '_imu', '_imu', '_camera', '_camera']


def test_result_folder_of_an_older_version_holds_no_camera_calibration(tmp_path: Path, motion_bag: Path) -> None:
    """Before runs/, the camera-IMU result replaced the camera one, and solving again started from that answer."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(motion_bag, result, grid, ['pinhole']).returncode == 0
    calib = json.loads((result / 'calibration.json').read_text())
    calib['value0']['T_imu_cam'][0].update(px=0.05)
    shutil.rmtree(result / 'runs')
    (result / 'calibration.json').write_text(json.dumps(calib))
    before = _result_files(result)

    proc = _run_imu_gui(motion_bag, result, grid, ('load_dataset',))
    assert proc.returncode == 1 and 'is already a camera-IMU result' in proc.stderr, proc.stderr[-2000:]
    gui = _run_gui(motion_bag, result, grid, ['pinhole'], ('load_dataset', 'save_calib'), dataset_type='bag2')
    assert gui.returncode == 1 and 'is a camera-IMU result; it is not loaded' in gui.stderr, gui.stderr[-2000:]
    assert _result_files(result) == before
    # A quaternion of zeros ended the program in that check.
    calib['value0']['T_imu_cam'][0].update(qx=0, qy=0, qz=0, qw=0)
    (result / 'calibration.json').write_text(json.dumps(calib))
    gui = _run_gui(motion_bag, result, grid, ['pinhole'], ('load_dataset',), dataset_type='bag2')
    assert gui.returncode == 0 and 'values that cannot be used; it is not loaded' in gui.stderr, gui.stderr[-2000:]
    # The camera step makes the folder usable again.
    assert _run_bag(motion_bag, result, grid, ['pinhole']).returncode == 0
    assert _run_imu_gui(motion_bag, result, grid, ('load_dataset',)).returncode == 0


@pytest.mark.parametrize('older_version', [False, True])
def test_calibration_put_in_by_hand_survives_the_imu_step(tmp_path: Path, bag: Path, older_version: bool) -> None:
    """The first save replaced an edited calibration.json, and the next step went back to the older camera run."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    if older_version:
        shutil.rmtree(result / 'runs')
    edited = json.loads((result / 'calibration.json').read_text())
    edited['value0']['intrinsics'][0]['intrinsics']['fx'] += 0.25
    (result / 'calibration.json').write_text(json.dumps(edited))
    by_hand = {name: (result / name).read_bytes() for name in ('calibration.json', 'calibration_cam_topics.txt')}

    first = _run_imu_gui(bag, result, grid, IMU_SOLVE, BAG_TOPICS[:1])
    assert first.returncode == 0, first.stdout[-2000:] + first.stderr[-2000:]
    assert _loaded_from(first) == f'{result}/calibration.json'
    start = _runs(result)[-2]
    assert start.name.endswith('_camera') and _result_files(start) == by_hand
    status = json.loads((result / 'run_status_imu.json').read_text())
    assert status['camera_calibration'] == str((start / 'calibration.json').resolve())

    again = _run_imu_gui(bag, result, grid, ('load_dataset',), BAG_TOPICS[:1])
    assert again.returncode == 0 and _loaded_from(again) == str(start / 'calibration.json'), again.stderr[-2000:]
    # Without it the camera-IMU result is not used in its place.
    shutil.rmtree(start)
    gone = _run_imu_gui(bag, result, grid, ('load_dataset',), BAG_TOPICS[:1])
    assert gone.returncode == 1 and 'the camera run it started from is not in' in gone.stderr, gone.stderr[-2000:]


def test_calibration_for_another_image_size_is_refused(tmp_path: Path, bag: Path, frames) -> None:
    """The image size in calibration.json was never compared with the images, so fx could be twice too large."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    half = _write_bag(tmp_path / 'half', [tuple(cv2.resize(img, (W // 2, H // 2)) for img in f) for f in frames])
    message = f'is for images of {W} x {H} px, but camera 0 of the dataset has {W // 2} x {H // 2} px'
    proc = _run_imu_gui(half, result, grid, ('load_dataset',), BAG_TOPICS[:1])
    assert proc.returncode == 1 and message in proc.stderr, proc.stdout[-2000:] + proc.stderr[-2000:]

    small = _mono_dataset(tmp_path, [cv2.resize(f[0], (W // 2, H // 2)) for f in frames], 'small')
    gui = _run_gui(small, result, grid, ['pinhole'], ('load_dataset', 'save_calib'))
    assert gui.returncode == 1 and message in gui.stderr, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert 'no finite calibration to save' in gui.stderr, gui.stderr[-2000:]


def test_imu_stage_save_needs_a_solve(tmp_path: Path, motion_bag: Path) -> None:
    """init_opt alone was enough to replace the camera result by a start with a translation of zero."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(motion_bag, result, grid, ['pinhole']).returncode == 0
    before = (result / 'calibration.json').read_bytes()
    proc = _run_imu_gui(motion_bag, result, grid, (*IMU_SOLVE[:5], 'save_calib'))
    assert proc.returncode == 1 and 'optimize has not run since init_opt' in proc.stderr, proc.stderr[-2000:]
    proc = _run_imu_gui(motion_bag, result, grid, (*IMU_SOLVE[:6], 'init_opt', 'save_calib'))
    assert proc.returncode == 1 and 'optimize has not run since init_opt' in proc.stderr, proc.stderr[-2000:]
    assert (result / 'calibration.json').read_bytes() == before


def test_imu_stage_refuses_a_gyro_that_reads_zero(tmp_path: Path, bag: Path, frames) -> None:
    """A gyro of zeros gave a half turn between camera and IMU, and init_cam_imu reported success."""
    def tamper(frame: int, topic: str, msg: Any) -> None:
        if topic == BAG_IMU_TOPIC:
            msg.angular_velocity.x = msg.angular_velocity.y = msg.angular_velocity.z = 0.0

    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    still = _write_bag(tmp_path / 'still', frames, tamper=tamper)
    proc = _run_imu_gui(still, result, grid, IMU_SOLVE[:4], BAG_TOPICS[:1])
    assert proc.returncode == 1 and 'the gyro did not record it' in proc.stderr, proc.stderr[-2000:]


def test_imu_stage_refuses_a_time_offset_longer_than_the_recording(tmp_path: Path, bag: Path) -> None:
    """Every frame fell off the spline, the IMU terms alone converged, and that was saved."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    calib = json.loads((result / 'calibration.json').read_text())
    for offset, code in ((-10**12, 1), (10**12, 1), (5_000_000, 0)):
        calib['value0']['cam_time_offset_ns'] = offset
        (result / 'calibration.json').write_text(json.dumps(calib))
        proc = _run_imu_gui(bag, result, grid, ('load_dataset',), BAG_TOPICS[:1])
        assert proc.returncode == code, proc.stdout[-2000:] + proc.stderr[-2000:]
        assert ('longer than the recording' in proc.stderr) == (code == 1), proc.stderr[-2000:]


def test_imu_stage_mocap_outside_the_recording_is_not_used(tmp_path: Path, motion_bag: Path) -> None:
    """Motion capture before the first gyro sample was paired with that sample and turned the marker."""
    rosbag2_py = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import serialize_message
    from geometry_msgs.msg import TransformStamped

    path = tmp_path / 'early_mocap'
    reader = rosbag2_py.SequentialReader()
    options = rosbag2_py.ConverterOptions('', '')
    reader.open(rosbag2_py.StorageOptions(uri=str(motion_bag), storage_id='mcap'), options)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'), options)
    for topic in reader.get_all_topics_and_types():
        writer.create_topic(topic)
    # 0.9 s at 40 Hz, turning fast about every axis, then one stamp twice and one position that is not a number.
    stamps = [s2e.FIRST_TIMESTAMP_NS - 960_000_000 + k * 25_000_000 for k in range(34)]
    for k, t_ns in enumerate([*stamps, stamps[-1], stamps[-1] + 1_000_000]):
        rvec = np.array([0.5 * np.sin(0.9 * k), 0.5 * np.sin(1.3 * k + 1), 0.5 * np.sin(0.7 * k + 2)])
        angle = float(np.linalg.norm(rvec))
        msg = TransformStamped()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t_ns, 10**9)
        q = msg.transform.rotation
        q.x, q.y, q.z = (float(v) for v in rvec / angle * np.sin(angle / 2))
        q.w = float(np.cos(angle / 2))
        if t_ns == stamps[-1] + 1_000_000:
            msg.transform.translation.x = float('nan')
        writer.write(BAG_MOCAP_TOPIC, serialize_message(msg), t_ns)
    while reader.has_next():
        writer.write(*reader.read_next())
    del writer, reader

    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(path, result, grid, ['pinhole']).returncode == 0
    proc = _run_imu_gui(path, result, grid, (*IMU_SOLVE, 'init_mocap', 'save_mocap_calib'))
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'ignored 2 mocap pose(s)' in proc.stderr, proc.stderr[-2000:]
    marker = json.loads((result / 'mocap_calibration.json').read_text())['value0']['T_imu_marker']
    assert max(abs(marker[k]) for k in ('qx', 'qy', 'qz')) < 0.05, marker


# --- One large calibration at a time (checklist 3c) ---

LOCK_WAIT_S = 60.0


def _large_run_env(monkeypatch: pytest.MonkeyPatch, lock_dir: Path, large: bool = True) -> Path:
    """Point the lock at a private folder; large=True makes every run count as large."""
    lock_dir.mkdir(exist_ok=True)
    lock_dir.chmod(0o700)  # the umask leaves group bits; the lock refuses them
    monkeypatch.setenv('BASALT_CALIB_LOCK_DIR', str(lock_dir))
    if large:
        monkeypatch.setenv('BASALT_CALIB_LARGE_RUN_BYTES', '1')
    else:
        monkeypatch.delenv('BASALT_CALIB_LARGE_RUN_BYTES', raising=False)
    return lock_dir / 'basalt_calib.lock'


def _lock_is_held(lock: Path) -> bool:
    """True when another open file holds the flock on lock."""
    if not lock.exists():
        return False
    with open(lock, 'rb') as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
        fcntl.flock(f, fcntl.LOCK_UN)
    return False


def _start_run(dataset: Path, result: Path, grid: Path) -> subprocess.Popen[str]:
    cmd = [str(BINARY), '--no-gui', '--dataset-path', str(dataset), '--dataset-type', 'euroc',
           '--aprilgrid', str(grid), '--result-path', str(result), '--cam-types', 'pinhole-radtan8']
    return subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)


def _wait_until_locked(proc: subprocess.Popen[str], lock: Path) -> None:
    """Wait until the lock file names proc.

    A flock probe from here could fall between the child's open and its flock,
    and make the child exit 1, so only the pid it writes after locking is read.
    """
    deadline = time.monotonic() + LOCK_WAIT_S
    while not (lock.exists() and lock.read_text() == str(proc.pid)):
        assert proc.poll() is None, 'the run ended before it was seen holding the lock'
        assert time.monotonic() < deadline, 'the run never took the lock'
        time.sleep(0.01)


def test_second_large_run_exits_1_and_the_first_finishes(tmp_path: Path, frames,
                                                         monkeypatch: pytest.MonkeyPatch) -> None:
    """Two large runs at once froze the machine; the second must refuse to load."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    lock = _large_run_env(monkeypatch, tmp_path / 'lockdir')
    first = _start_run(dataset, tmp_path / 'first', grid)
    _wait_until_locked(first, lock)
    # Paused, so it cannot finish and drop the lock before the second tries.
    first.send_signal(signal.SIGSTOP)
    try:
        second = _run(dataset, tmp_path / 'second', grid, ['pinhole-radtan8'])
    finally:
        first.send_signal(signal.SIGCONT)
    out, err = first.communicate(timeout=600)
    assert second.returncode == 1, second.stdout[-2000:] + second.stderr[-2000:]
    assert 'another large calibration holds' in second.stderr, second.stderr[-2000:]
    assert f'(process {first.pid})' in second.stderr, second.stderr[-2000:]
    assert not (tmp_path / 'second' / 'calibration.json').exists()
    assert first.returncode == 0, out[-2000:] + err[-2000:]
    assert (tmp_path / 'first' / 'calibration.json').is_file()


def test_imu_step_refuses_to_load_while_a_large_run_holds_the_lock(
        tmp_path: Path, motion_bag: Path, motion_camera_result: Path,
        monkeypatch: pytest.MonkeyPatch) -> None:
    """The lock is shared by both programs."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    shutil.copytree(motion_camera_result, result)
    lock = _large_run_env(monkeypatch, tmp_path / 'lockdir')
    with os.fdopen(os.open(lock, os.O_RDWR | os.O_CREAT, 0o600), 'w') as held:
        fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
        refused = _run_imu_gui(motion_bag, result, grid, ('load_dataset',))
    assert refused.returncode == 1, refused.stdout[-2000:] + refused.stderr[-2000:]
    assert 'another large calibration holds' in refused.stderr, refused.stderr[-2000:]
    loaded = _run_imu_gui(motion_bag, result, grid, ('load_dataset',))
    assert loaded.returncode == 0, loaded.stdout[-2000:] + loaded.stderr[-2000:]


def test_two_small_runs_work_together(tmp_path: Path, frames, monkeypatch: pytest.MonkeyPatch) -> None:
    """Small sets take no lock, so script tests still run while the app is open."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    lock = _large_run_env(monkeypatch, tmp_path / 'lockdir', large=False)
    runs = [_start_run(dataset, tmp_path / name, grid) for name in ('a', 'b')]
    outputs = [proc.communicate(timeout=600) for proc in runs]
    for proc, (out, err) in zip(runs, outputs):
        assert proc.returncode == 0, out[-2000:] + err[-2000:]
        assert 'RAM: this run needs about' in out, out[-2000:]
        assert 'another large calibration' not in err, err[-2000:]
    assert not lock.exists()


def test_killed_large_run_leaves_no_stuck_lock(tmp_path: Path, frames, monkeypatch: pytest.MonkeyPatch) -> None:
    """flock is dropped by the kernel; a lock file alone would block every later run."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    lock = _large_run_env(monkeypatch, tmp_path / 'lockdir')
    victim = _start_run(dataset, tmp_path / 'killed', grid)
    _wait_until_locked(victim, lock)
    victim.send_signal(signal.SIGKILL)
    victim.communicate(timeout=60)
    assert victim.returncode == -signal.SIGKILL
    assert lock.exists() and not _lock_is_held(lock)
    after = _run(dataset, tmp_path / 'after', grid, ['pinhole-radtan8'])
    assert after.returncode == 0, after.stdout[-2000:] + after.stderr[-2000:]


def test_lock_file_that_cannot_be_opened_refuses_the_run(tmp_path: Path, frames,
                                                         monkeypatch: pytest.MonkeyPatch) -> None:
    """A run that cannot lock may be a second large run: refuse it, with its own message."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    missing = tmp_path / 'private'
    missing.mkdir(mode=0o700)
    missing.chmod(0o500)  # private, but the lock file cannot be made in it
    monkeypatch.setenv('BASALT_CALIB_LOCK_DIR', str(missing))
    monkeypatch.setenv('BASALT_CALIB_LARGE_RUN_BYTES', '1')
    proc = _run(dataset, tmp_path / 'result', grid, ['pinhole-radtan8'])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'cannot be opened' in proc.stderr and 'this run is refused' in proc.stderr, proc.stderr[-2000:]
    assert 'Wait for it to finish' not in proc.stderr
    assert not (tmp_path / 'result' / 'calibration.json').exists()


@pytest.mark.parametrize('kind', ['shared_mode', 'hard_link', 'fifo'])
def test_lock_file_others_could_use_is_refused(tmp_path: Path, frames, monkeypatch: pytest.MonkeyPatch,
                                               kind: str) -> None:
    """A lock file placed or linked by someone else must not be trusted."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    lock = _large_run_env(monkeypatch, tmp_path / 'lockdir')
    if kind == 'fifo':
        os.mkfifo(lock, 0o600)
    else:
        lock.write_text('')
        lock.chmod(0o644 if kind == 'shared_mode' else 0o600)
        if kind == 'hard_link':
            os.link(lock, tmp_path / 'lockdir' / 'other_name')
    proc = _run(dataset, tmp_path / 'result', grid, ['pinhole-radtan8'])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'cannot be used' in proc.stderr, proc.stderr[-2000:]


def test_bad_large_run_bytes_keeps_the_default(tmp_path: Path, frames, monkeypatch: pytest.MonkeyPatch) -> None:
    """strtoull reads -1 as the largest number, which turned the lock off."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    _large_run_env(monkeypatch, tmp_path / 'lockdir', large=False)
    monkeypatch.setenv('BASALT_CALIB_LARGE_RUN_BYTES', '-1')
    proc = _run(dataset, tmp_path / 'result', grid, ['pinhole-radtan8'])
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert "BASALT_CALIB_LARGE_RUN_BYTES='-1' is not a whole number" in proc.stderr, proc.stderr[-2000:]
