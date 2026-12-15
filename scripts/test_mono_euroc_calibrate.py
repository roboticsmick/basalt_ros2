"""End-to-end tests: basalt_calibrate --no-gui on synthetic EuRoC datasets.

Renders a Kalibr-style AprilGrid seen by a known pinhole camera, runs the real
binary, and checks the recovered intrinsics. Needs a built basalt_calibrate:
set BASALT_CALIBRATE, or build into ros2_ws/build/basalt_ros2/.

Run from src/basalt_ros2: python3 -m pytest scripts/test_mono_euroc_calibrate.py
"""

import csv
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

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


def _render(tex: np.ndarray, R: np.ndarray, t: np.ndarray,
            K: np.ndarray = K_TRUE, size: tuple[int, int] = (W, H)) -> np.ndarray | None:
    """Render the board, or None if any grid corner falls near the image edge."""
    corners = np.array([[x * TAG_SIZE * (1 + TAG_SPACING) + dx, y * TAG_SIZE * (1 + TAG_SPACING) + dy, 0]
                        for y in range(TAG_ROWS) for x in range(TAG_COLS)
                        for dx, dy in ((0, 0), (TAG_SIZE, 0), (TAG_SIZE, TAG_SIZE), (0, TAG_SIZE))])
    cam = (R @ corners.T).T + t
    px = (K @ cam.T).T
    px = px[:, :2] / px[:, 2:]
    w, h = size
    if cam[:, 2].min() <= 0.1 or px[:, 0].min() < 30 or px[:, 0].max() > w - 30 \
            or px[:, 1].min() < 30 or px[:, 1].max() > h - 30:
        return None
    homography = K @ np.column_stack([R[:, 0], R[:, 1], t]) @ _texel_to_board()
    return cv2.warpPerspective(tex, homography, (w, h), flags=cv2.INTER_LINEAR,
                               borderMode=cv2.BORDER_CONSTANT, borderValue=128)


def _render_set(n: int) -> list[tuple[np.ndarray, np.ndarray]]:
    """Render n frames as (cam0, cam1) images; cam1 sits BASELINE from cam0."""
    tex = _board_texture()
    frames = []
    for R, t in _poses(4 * n):
        img0 = _render(tex, R, t)
        img1 = _render(tex, R, t - BASELINE)
        if img0 is not None and img1 is not None:
            frames.append((img0, img1))
        if len(frames) == n:
            return frames
    raise AssertionError(f'only {len(frames)} of {n} frames fit in the image')


def _aprilgrid(tmp_path: Path) -> Path:
    path = tmp_path / 'aprilgrid.json'
    path.write_text(json.dumps({'tagCols': TAG_COLS, 'tagRows': TAG_ROWS,
                                'tagSize': TAG_SIZE, 'tagSpacing': TAG_SPACING}))
    return path


def _run(dataset: Path, result: Path, grid: Path, cam_types: list[str],
         extra: tuple[str, ...] = (), prefix: tuple[str, ...] = ()) -> subprocess.CompletedProcess:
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


def _warnings(proc: subprocess.CompletedProcess) -> int:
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
    second = _mono_dataset(tmp_path, [f[1] for f in frames], 'second')
    proc = _run(second, result, grid, ['pinhole'])
    assert proc.returncode == 1
    assert 'another dataset' in proc.stderr
    assert not (result / 'calibration.json').exists()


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
    assert status['holdout_every'] == 4 and status['holdout_converged'] is True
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
    assert 'radtan8_terms' not in json.loads((tmp_path / 'default' / 'run_status.json').read_text())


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


@pytest.mark.parametrize('value', ['nan', '-nan', '-1', '1000.5', 'abc'])
def test_reject_px_bad_values_refused(tmp_path: Path, frames, value: str) -> None:
    """H-G3h1: NaN passed the range check and aborted; every bad value must be refused cleanly."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    proc = _run(dataset, tmp_path / 'out', grid, ['pinhole'], ('--reject-px', value))
    assert proc.returncode > 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert '--reject-px' in proc.stderr
    if 'nan' in value:   # the other values are refused by the CLI parser itself
        assert proc.returncode == 1 and 'must be a number from 0 to 1000' in proc.stderr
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
             extra: tuple[str, ...] = ()) -> subprocess.CompletedProcess:
    """Run basalt_calibrate with its GUI in an offscreen window and scripted button presses."""
    assert BINARY.is_file(), f'build basalt_calibrate first, or set BASALT_CALIBRATE: {BINARY}'
    cmd = [str(BINARY), '--dataset-path', str(dataset), '--dataset-type', 'euroc', '--aprilgrid', str(grid),
           '--result-path', str(result), '--cam-types', *cam_types, '--gui-press', *press, '--gui-quit', *extra]
    # Pangolin's EGL window: nothing appears on the desktop.
    env = dict(os.environ, PANGOLIN_WINDOW_URI='headless://')
    return subprocess.run(cmd, capture_output=True, text=True, timeout=600, env=env)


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


def test_gui_save_calib_reports_a_failed_write(tmp_path: Path, frames) -> None:
    """H-G7: save_calib that cannot write exits 1 instead of printing Saved or ending the program."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    first = _run(dataset, tmp_path / 'out', grid, ['pinhole'])
    assert first.returncode == 0, first.stdout[-3000:] + first.stderr[-3000:]

    # The YAML writer throws when its target cannot be opened; a folder of that name does it.
    (tmp_path / 'out' / 'calibration.yaml').mkdir()
    gui = _run_gui(dataset, tmp_path / 'out', grid, ['pinhole'], ('load_dataset', 'save_calib'),
                   ('--output-format', 'yaml'))
    assert gui.returncode == 1, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert 'Cannot write calibration YAML' in gui.stderr

    (tmp_path / 'out' / 'calibration.json').chmod(0o444)
    gui = _run_gui(dataset, tmp_path / 'out', grid, ['pinhole'], ('load_dataset', 'save_calib'))
    assert gui.returncode == 1, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert 'cannot write' in gui.stderr and 'Saved calibration' not in gui.stdout


@pytest.mark.skipif(os.geteuid() == 0, reason='root can write into a read-only folder')
def test_gui_run_all_survives_an_unwritable_folder(tmp_path: Path, frames) -> None:
    """H-G7: an exception inside run_all, here from the YAML writer, gives exit 1 instead of ending the program."""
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
    assert gui.stderr.count('run_all stopped') == 2 and f'Result path: {out}' in gui.stderr, gui.stderr[-2000:]
    assert gui.stdout.count('run_all finished with exit code 1') == 2, gui.stdout[-2000:]
    assert 'no finite calibration to save' in gui.stderr and 'nothing to initialise' in gui.stderr, gui.stderr[-2000:]


def test_gui_run_all_drops_corners_of_a_truncated_cache(tmp_path: Path, frames) -> None:
    """H-G7k13: a corner cache that stops part way leaves no corners behind for the overlay or the next button."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    out = tmp_path / 'out'
    first = _run(dataset, out, grid, ['pinhole'])
    assert first.returncode == 0, first.stdout[-3000:] + first.stderr[-3000:]
    (cache,) = out.glob('*_detected_corners.cereal')
    data = cache.read_bytes()
    cache.write_bytes(data[:-16])   # the good corners still load; the rejected ones, stored last, do not

    gui = _run_gui(dataset, out, grid, ['pinhole'], ('run_all', 'init_cam_intr', 'detect_corners'))
    assert gui.returncode == 1, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert 'run_all stopped' in gui.stderr and f'Result path: {out}' in gui.stderr, gui.stderr[-2000:]
    # The window draws no frame in a scripted run, so the state is checked through the next button instead.
    assert 'No corners detected' in gui.stderr, gui.stderr[-2000:]
    assert 'Started camera intrinsics initialization' not in gui.stdout
    # detect_corners is the way back, and it replaces the damaged cache.
    assert 'Done detecting corners' in gui.stdout and cache.read_bytes() == data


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
    assert 'corners not detected or not cached in' in run.stderr, run.stderr[-2000:]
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
BAG_MOCAP_TOPIC = '/mocap/pose'


def _write_bag(path: Path, pairs: list[tuple[np.ndarray, np.ndarray]], images: bool = True,
               tamper=None, imu: bool = True, extra_imu_ns: tuple[int, ...] = (), mocap: bool = False) -> Path:
    """Write the frame pairs as a two-camera bag with one IMU message per frame; skips without ROS 2.

    With images or imu False those topics are declared but hold no message. tamper(frame, topic, msg), if
    given, may change each image message before it is written. extra_imu_ns adds IMU messages at those times.
    mocap adds a motion capture topic with one fixed pose per frame.
    """
    rosbag2_py = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import serialize_message
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import Image, Imu

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {BAG_TOPICS[0]: 'sensor_msgs/msg/Image', BAG_TOPICS[1]: 'sensor_msgs/msg/Image',
             BAG_IMU_TOPIC: 'sensor_msgs/msg/Imu'}
    if mocap:
        types[BAG_MOCAP_TOPIC] = 'geometry_msgs/msg/TransformStamped'
    for i, (name, msg_type) in enumerate(types.items()):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=msg_type, serialization_format='cdr'))
    with_imu = imu
    for i, pair in enumerate(pairs):
        t_ns = s2e.FIRST_TIMESTAMP_NS + i * s2e.TIMESTAMP_STEP_NS
        imu = Imu()
        imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(t_ns, 10**9)
        imu.linear_acceleration.z = 9.81
        if with_imu:
            writer.write(BAG_IMU_TOPIC, serialize_message(imu), t_ns)
        if mocap:
            pose = TransformStamped()
            pose.header.stamp = imu.header.stamp
            writer.write(BAG_MOCAP_TOPIC, serialize_message(pose), t_ns)
        for topic, img in zip(BAG_TOPICS, pair if images else ()):
            msg = Image()
            msg.header.stamp = imu.header.stamp
            msg.height, msg.width = img.shape
            msg.encoding, msg.step = 'mono8', img.shape[1]
            msg.data = img.tobytes()
            if tamper is not None:
                tamper(i, topic, msg)
            writer.write(topic, serialize_message(msg), t_ns)
    for t_ns in extra_imu_ns:
        imu = Imu()
        imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(t_ns, 10**9)
        imu.linear_acceleration.z = 9.81
        writer.write(BAG_IMU_TOPIC, serialize_message(imu), t_ns)
    del writer   # closes the bag
    return path


@pytest.fixture(scope='module')
def bag(tmp_path_factory, frames) -> Path:
    return _write_bag(tmp_path_factory.mktemp('bag') / 'two_cams', frames)


def _run_bag(bag_path: Path, result: Path, grid: Path, cam_types: list[str],
             topics: tuple[str, ...] = (), dataset_type: str = 'bag2') -> subprocess.CompletedProcess:
    assert BINARY.is_file(), f'build basalt_calibrate first, or set BASALT_CALIBRATE: {BINARY}'
    cmd = [str(BINARY), '--no-gui', '--dataset-path', str(bag_path), '--dataset-type', dataset_type,
           '--aprilgrid', str(grid), '--result-path', str(result), '--cam-types', *cam_types]
    if topics:
        cmd += ['--cam-topics', *topics]
    return subprocess.run(cmd, capture_output=True, text=True, timeout=600)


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


def _short_data(msg) -> None:
    msg.data = bytes(msg.data)[:len(msg.data) // 2]


def _huge_step(msg) -> None:
    msg.step = 2**31


def _long_frame_id(msg) -> None:
    msg.header.frame_id = '9' * 25


@pytest.mark.parametrize('change, skipped_frames', [(_short_data, 1), (_huge_step, 1), (_long_frame_id, 0)])
def test_bag_image_that_does_not_fit_its_data_is_skipped(tmp_path: Path, frames, change, skipped_frames: int) -> None:
    """The reader trusted width, height and step against the data size, and std::stol threw on a long frame_id."""
    def tamper(frame: int, topic: str, msg) -> None:
        if frame == TAMPERED_FRAME and topic == BAG_TOPICS[0]:
            change(msg)

    bag_path = _write_bag(tmp_path / 'tampered', frames, tamper=tamper)
    result = tmp_path / 'result'
    proc = _run_bag(bag_path, result, _aprilgrid(tmp_path), ['pinhole'], BAG_TOPICS[:1])
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]
    # Each read of the frame reports it; only the tampered frame is reported.
    skipped = {line for line in proc.stderr.splitlines() if 'frame skipped' in line}
    assert len(skipped) == skipped_frames, proc.stderr[-2000:]
    assert _intrinsics(result)[0]['fx'] == pytest.approx(K_TRUE[0, 0], rel=0.005)


def test_bag_camera_with_every_frame_bad_is_refused(tmp_path: Path, frames) -> None:
    """The image size probe read past the last frame and a null image when no frame had both cameras."""
    def tamper(frame: int, topic: str, msg) -> None:
        if topic == BAG_TOPICS[1]:
            _short_data(msg)

    bag_path = _write_bag(tmp_path / 'right_bad', frames, tamper=tamper)
    result = tmp_path / 'result'
    proc = _run_bag(bag_path, result, _aprilgrid(tmp_path), ['pinhole', 'pinhole'])
    assert proc.returncode == 1, proc.stdout[-3000:] + proc.stderr[-3000:]
    assert 'no frame has an image from every camera' in proc.stderr, proc.stderr[-2000:]
    assert not (result / 'calibration.json').exists()


def test_cam_topics_refused_for_a_dataset_without_topics(tmp_path: Path, frames) -> None:
    dataset = _mono_dataset(tmp_path, [f[0] for f in frames])
    proc = _run(dataset, tmp_path / 'result', _aprilgrid(tmp_path), ['pinhole'], ('--cam-topics', '/cam'))
    assert proc.returncode == 1
    assert '--cam-topics needs a ROS 2 bag' in proc.stderr
    assert not (tmp_path / 'result' / 'calibration.json').exists()


def _run_imu_gui(bag_path: Path, result: Path, grid: Path, press: tuple[str, ...],
                 topics: tuple[str, ...] = (), extra: tuple[str, ...] = ()) -> subprocess.CompletedProcess:
    """Run basalt_calibrate_imu in an offscreen window with scripted button presses."""
    assert IMU_BINARY.is_file(), f'build basalt_calibrate_imu first: {IMU_BINARY}'
    cmd = [str(IMU_BINARY), '--dataset-path', str(bag_path), '--dataset-type', 'bag2', '--aprilgrid', str(grid),
           '--result-path', str(result), '--gui-press', *press, '--gui-quit', *extra]
    if topics:
        cmd += ['--cam-topics', *topics]
    env = dict(os.environ, PANGOLIN_WINDOW_URI='headless://')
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


def test_imu_stage_init_mocap_needs_imu_samples(tmp_path: Path, bag: Path, frames) -> None:
    """init_mocap read gyro sample -1 when the bag had motion capture poses and fewer than two IMU samples."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    no_imu = _write_bag(tmp_path / 'mocap_no_imu', frames, imu=False, mocap=True)
    proc = _run_imu_gui(no_imu, result, grid, ('load_dataset', 'init_mocap'), BAG_TOPICS[:1])
    assert proc.returncode == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    assert 'init_mocap not run' in proc.stderr, proc.stderr[-2000:]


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
    cmd = [str(IMU_BINARY), '--dataset-path', str(dataset), '--dataset-type', 'euroc', '--aprilgrid',
           str(_aprilgrid(tmp_path)), '--result-path', str(result), '--gui-press', 'load_dataset', '--gui-quit',
           '--cam-topics', '/cam']
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=120,
                          env=dict(os.environ, PANGOLIN_WINDOW_URI='headless://'))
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
    """Without noise flags the saved calibration carries the BNO086 defaults (owner, 2026-12-14)."""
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
    """save_calib before init_opt reported success, a failed write printed Saved, and a YAML error ended the program."""
    grid = _aprilgrid(tmp_path)
    result = tmp_path / 'result'
    assert _run_bag(bag, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    early = _run_imu_gui(bag, result, grid, ('load_dataset', 'save_calib'), BAG_TOPICS[:1])
    assert early.returncode == 1, early.stdout[-2000:] + early.stderr[-2000:]
    assert 'nothing to save' in early.stderr and 'Saved calibration' not in early.stdout

    press = ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_cam_imu', 'init_opt', 'optimize', 'save_calib')
    # The YAML writer throws when its target cannot be opened; a folder of that name does it.
    (result / 'calibration.yaml').mkdir()
    yaml = _run_imu_gui(bag, result, grid, press, BAG_TOPICS[:1], ('--output-format', 'yaml'))
    assert yaml.returncode == 1, yaml.stdout[-2000:] + yaml.stderr[-2000:]
    assert 'Cannot write calibration YAML' in yaml.stderr
    (result / 'calibration.yaml').rmdir()

    (result / 'calibration.json').chmod(0o444)
    read_only = _run_imu_gui(bag, result, grid, press, BAG_TOPICS[:1])
    assert read_only.returncode == 1, read_only.stdout[-2000:] + read_only.stderr[-2000:]
    assert 'cannot write' in read_only.stderr and 'Saved calibration' not in read_only.stdout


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
                          env=dict(os.environ, PANGOLIN_WINDOW_URI='headless://'))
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


def _imu_sample(t: float) -> tuple[np.ndarray, np.ndarray]:
    """Gyro and accelerometer readings of an IMU that sits in the camera frame, by central differences."""
    h = 1e-3
    R, p = _camera_in_board(t)
    R_next, p_next = _camera_in_board(t + h)
    R_prev, p_prev = _camera_in_board(t - h)
    skew = R.T @ (R_next - R_prev) / (2 * h)
    gyro = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
    accel = R.T @ ((p_next - 2 * p + p_prev) / h**2 + MOTION_GRAVITY)
    return gyro, accel


@pytest.fixture(scope='module')
def motion_bag(tmp_path_factory) -> Path:
    """One camera moving smoothly in front of the board, with the IMU readings that motion gives."""
    rosbag2_py = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image, Imu

    path = tmp_path_factory.mktemp('motion') / 'cam_imu'
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    for i, (name, msg_type) in enumerate(((BAG_TOPICS[0], 'sensor_msgs/msg/Image'),
                                          (BAG_IMU_TOPIC, 'sensor_msgs/msg/Imu'))):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=msg_type, serialization_format='cdr'))
    tex = _board_texture()
    noise = np.random.default_rng(3)
    start_ns = s2e.FIRST_TIMESTAMP_NS
    frame_every = MOTION_IMU_HZ // MOTION_FRAME_HZ
    frames_written = 0
    for k in range(int(MOTION_SECONDS * MOTION_IMU_HZ)):
        t = k / MOTION_IMU_HZ
        t_ns = start_ns + k * (10**9 // MOTION_IMU_HZ)
        gyro, accel = _imu_sample(t)
        # Sensor noise: without it the solver's increment test fires and the cost test is never needed.
        gyro, accel = gyro + noise.normal(0, 0.003, 3), accel + noise.normal(0, 0.05, 3)
        imu = Imu()
        imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(t_ns, 10**9)
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = (float(v) for v in gyro)
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = (float(v) for v in accel)
        writer.write(BAG_IMU_TOPIC, serialize_message(imu), t_ns)
        img = _render(tex, *_motion_pose(t)) if k % frame_every == 0 else None
        if img is not None:
            msg = Image()
            msg.header.stamp = imu.header.stamp
            msg.height, msg.width = img.shape
            msg.encoding, msg.step = 'mono8', img.shape[1]
            msg.data = img.tobytes()
            writer.write(BAG_TOPICS[0], serialize_message(msg), t_ns)
            frames_written += 1
    del writer
    assert frames_written >= 100, f'only {frames_written} frames fit in the image'
    return path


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
