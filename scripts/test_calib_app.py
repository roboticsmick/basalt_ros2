"""Script tests of the browser calibration app's server (checklist 7b, 9a, 10a, 5b, 14a).

Each test starts basalt_calibrate without --no-gui or --gui-quit, so it serves the
app; BASALT_CALIB_NO_BROWSER keeps a browser from opening.
"""

import http.client
import json
import os
import re
import subprocess
import time
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import numpy.typing as npt
import pytest

from test_mono_euroc_calibrate import (BAG_IMU_TOPIC, BAG_STILL_IMU_TOPIC, BAG_TOPICS, BASELINE, BINARY, H, IMU_BINARY, IMU_IN_CAMERA, K_TRUE, W, _aprilgrid, _board_texture, _camera_stage,
                                       _corner_pixels, _fisheye_frames, _imu_in_board, _imu_sample, _large_run_env,
                                       _lock_is_held, _mono_dataset, _motion_pose, _outlier_frames,
                                       _pairs_with_a_wider_held_out_rig, _poses, _render, _render_set, _run, _run_bag,
                                       _run_gui, _shuffled_frames, _stereo_dataset, _true_corners, _write_bag,
                                       _write_motion_bag)

START_WAIT_S = 30.0
RUN_WAIT_S = 600.0


@pytest.fixture(scope='module')
def app_frames():
    return _render_set(12)


class App:
    """One running app, its address and token."""

    def __init__(self, proc: subprocess.Popen[bytes], port: int, token: str, log: Path):
        self.proc, self.port, self.token, self.log = proc, port, token, log

    def request(self, method: str, path: str, body: Any = None, headers: dict[str, str] | None = None,
                token: bool = True) -> tuple[int, Any]:
        conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=30)
        h = {'Host': f'127.0.0.1:{self.port}'}
        if token:
            h['X-Calib-Token'] = self.token
        if body is not None:
            h['Content-Type'] = 'application/json'
        h.update(headers or {})
        conn.request(method, path, body=None if body is None else json.dumps(body), headers=h)
        reply = conn.getresponse()
        data = reply.read()
        conn.close()
        try:
            return reply.status, json.loads(data)
        except ValueError:
            return reply.status, data.decode(errors='replace')

    def raw(self, path: str) -> tuple[int, dict[str, str], bytes]:
        """GET with the token; status, headers and the body as bytes."""
        conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=30)
        conn.request('GET', path, headers={'Host': f'127.0.0.1:{self.port}', 'X-Calib-Token': self.token})
        reply = conn.getresponse()
        data = reply.read()
        conn.close()
        return reply.status, dict(reply.getheaders()), data

    def wait_idle(self) -> dict[str, Any]:
        deadline = time.monotonic() + RUN_WAIT_S
        while True:
            status, state = self.request('GET', '/api/state')
            assert status == 200, state
            if not state['running'] and state['progress']['job'] != 'running':
                return state
            assert time.monotonic() < deadline, 'the run did not end'
            time.sleep(0.2)


def _start_app(args: list, log: Path, env_extra: dict[str, str] | None = None, binary: Path = BINARY,
               browser: bool = False, cwd: Path | None = None) -> subprocess.Popen[bytes]:
    env = {k: v for k, v in os.environ.items() if k not in ('DISPLAY', 'WAYLAND_DISPLAY')}
    env.update({'BASALT_CALIB_IDLE_EXIT_S': '600'})
    if not browser:
        env['BASALT_CALIB_NO_BROWSER'] = '1'
    env.update(env_extra or {})
    with open(log, 'wb') as out:
        return subprocess.Popen([str(binary), *args], stdout=out, stderr=subprocess.STDOUT, env=env, cwd=cwd)


def _address(proc: subprocess.Popen[bytes], log: Path) -> tuple[int, str]:
    deadline = time.monotonic() + START_WAIT_S
    while True:
        m = re.search(r'http://127\.0\.0\.1:(\d+)/\?t=([0-9a-f]+)', log.read_text(errors='replace'))
        if m:
            return int(m.group(1)), m.group(2)
        assert proc.poll() is None, log.read_text(errors='replace')[-2000:]
        assert time.monotonic() < deadline, 'the app printed no address'
        time.sleep(0.1)


@pytest.fixture
def app(tmp_path: Path, app_frames) -> Iterator[App]:
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in app_frames])
    log = tmp_path / 'app.log'
    args = ['--dataset-path', str(dataset), '--dataset-type', 'euroc', '--aprilgrid', str(grid),
            '--result-path', str(tmp_path / 'result'), '--cam-types', 'pinhole']
    proc = _start_app(args, log)
    port, token = _address(proc, log)
    yield App(proc, port, token, log)
    if proc.poll() is None:
        proc.terminate()
        proc.wait(timeout=30)


def test_app_refuses_requests_without_token_host_or_origin(app: App) -> None:
    assert app.request('GET', '/api/state')[0] == 200
    assert app.request('GET', '/api/state', token=False)[0] == 403
    assert app.request('GET', '/api/state', headers={'X-Calib-Token': '0' * 32})[0] == 403
    assert app.request('GET', '/api/state', headers={'Host': 'evil.example:80'})[0] == 403
    assert app.request('GET', '/api/state', headers={'Origin': 'http://evil.example'})[0] == 403
    assert app.request('GET', '/api/state', headers={'Origin': f'http://localhost:{app.port}'})[0] == 200
    assert app.request('GET', f'/?t={app.token}', token=False)[0] == 200
    assert app.request('GET', '/', token=False)[0] == 403
    # The page's files are public code and need no token, but still the Host.
    assert app.request('GET', '/static/app.js', token=False)[0] == 200
    assert app.request('GET', '/static/app.js', token=False, headers={'Host': 'evil.example'})[0] == 403


def test_app_listens_on_loopback_only(app: App) -> None:
    listening = []
    for line in Path('/proc/net/tcp').read_text().splitlines()[1:]:
        local, state = line.split()[1], line.split()[3]
        if state == '0A' and int(local.split(':')[1], 16) == app.port:
            listening.append(local.split(':')[0])
    assert listening == ['0100007F'], listening
    assert not any(int(line.split()[1].split(':')[1], 16) == app.port
                   for line in Path('/proc/net/tcp6').read_text().splitlines()[1:]
                   if line.split()[3] == '0A')


def test_app_run_all_gives_the_files_of_a_no_gui_run(app: App, tmp_path: Path) -> None:
    """Checklist 10a: the page's RUN ALL is the --no-gui run, byte for byte."""
    status, reply = app.request('POST', '/api/run', {'step': 'all'})
    assert status == 409 and 'confirm' in reply['error'], reply
    assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
    status, reply = app.request('POST', '/api/run', {'step': 'all'})
    assert status == 200, reply
    state = app.wait_idle()
    assert state['progress']['job'] == 'done', state['progress']
    assert state['progress']['camera_state'] == 'saved', state['progress']
    assert state['progress']['stopped_reason'] == 'the recording has no IMU data'
    assert state['results']['camera']['grade']['pass'] is True
    reference = tmp_path / 'reference'
    cfg = state['config']
    ref = _run(Path(cfg['dataset_path']), reference, Path(cfg['aprilgrid_path']), ['pinhole'])
    assert ref.returncode == 0, ref.stderr[-2000:]
    for name in ('calibration.json', 'per_image_reprojection.csv', 'run_status.json'):
        assert (Path(cfg['result_path']) / name).read_bytes() == (reference / name).read_bytes(), name


def test_image_view_gives_pictures_and_the_marks_of_the_report(app: App, app_frames) -> None:
    """Checklist 15a: pictures and marks only after a run, and the marks agree with the report."""
    state = app.request('GET', '/api/state')[1]
    assert state['view']['camera'] is None and state['view']['imu'] is None
    assert app.request('GET', '/api/frame?i=0&cam=0')[0] == 404
    assert app.request('GET', '/api/overlay?step=camera&i=0&cam=0')[0] == 404
    assert app.request('GET', '/api/frame?i=0&cam=0', token=False)[0] == 403
    assert app.request('GET', '/api/overlay?step=camera&i=0&cam=0', token=False)[0] == 403

    assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
    assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
    state = app.wait_idle()
    assert state['progress']['camera_state'] == 'saved', state['progress']
    n = len(app_frames)
    assert state['view']['camera'] == {'frames': n, 'cams': 1, 'solved': True}, state['view']
    assert state['view']['imu'] is None

    report = (Path(state['config']['result_path']) / 'per_image_reprojection.csv').read_text().splitlines()[1:]
    assert len(report) == n
    height, width = app_frames[0][0].shape[:2]
    true_corners = _true_corners(n)

    def off_a_corner(points: list, frame: int) -> float:
        """Largest distance from a mark to the nearest real grid corner, px."""
        d = np.linalg.norm(np.asarray(points)[:, None, :] - true_corners[frame][None, :, :], axis=2)
        return float(d.min(axis=1).max())

    for i, row in enumerate(report):
        fields = row.split(',')
        status, marks = app.request('GET', f'/api/overlay?step=camera&i={i}&cam=0')
        assert status == 200 and marks['ok'], marks
        assert len(marks['corners']) == len(marks['ids']) == int(fields[2])
        assert marks['has_pose'] and marks['solved'] and not marks['held_out'] and not marks['dropped']
        assert marks['mean_px'] == pytest.approx(float(fields[5]), abs=1e-3)
        assert len(marks['solved_points']) == len(marks['solved_ids']) > 0
        assert all(0 <= x < width and 0 <= y < height for x, y in marks['corners'])
        # The marks sit on the corners that were rendered into the frame.
        assert off_a_corner(marks['corners'], i) < 1.0, i
        assert off_a_corner(marks['solved_points'], i) < 1.0, i
    status, headers, jpeg = app.raw('/api/frame?i=3&cam=0')
    assert status == 200 and headers['Content-Type'] == 'image/jpeg'
    picture = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_UNCHANGED)
    assert (int(headers['X-Full-Width']), int(headers['X-Full-Height'])) == (width, height)
    assert picture.shape == (height, width) if width <= 1600 else picture.shape[1] == 1600
    # The same picture as the recording's, within JPEG loss.
    assert float(np.mean(np.abs(picture.astype(float) - app_frames[3][0].astype(float)))) < 4.0
    assert app.raw('/api/frame?i=3&cam=0')[2] == jpeg  # the kept copy

    for path in (f'/api/frame?i={n}&cam=0', '/api/frame?i=0&cam=1', f'/api/overlay?step=camera&i={n}&cam=0',
                 '/api/overlay?step=camera&i=0&cam=1', '/api/overlay?step=imu&i=0&cam=0'):
        assert app.request('GET', path)[0] == 404, path
    for path in ('/api/frame?i=x&cam=0', '/api/frame?cam=0', '/api/frame?i=-1&cam=0', '/api/frame?i=0&cam=99',
                 '/api/overlay?step=other&i=0&cam=0', '/api/overlay?step=camera&i=1e3&cam=0'):
        assert app.request('GET', path)[0] == 400, path


def test_image_view_marks_held_out_and_rejected_corners(tmp_path: Path, app_frames) -> None:
    """Checklist 15a: held-out frames, rejected corners and a dropped frame are told apart."""
    few, many = _outlier_frames()
    images = [f[0] for f in app_frames] + [few, many]  # 12 and 13 are training frames
    args = ['--dataset-path', str(_mono_dataset(tmp_path, images)), '--dataset-type', 'euroc',
            '--aprilgrid', str(_aprilgrid(tmp_path)), '--result-path', str(tmp_path / 'result'), '--cam-types', 'pinhole']
    log = tmp_path / 'app.log'
    proc = _start_app(args, log)
    app = App(proc, *_address(proc, log), log)
    try:
        assert app.request('POST', '/api/config', {'grid_confirmed': True, 'holdout_every': 4, 'reject_px': 2.0})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        state = app.wait_idle()
        assert state['view']['camera'] == {'frames': len(images), 'cams': 1, 'solved': True}, state['progress']
        report = (Path(state['config']['result_path']) / 'per_image_reprojection.csv').read_text().splitlines()
        assert report[0].endswith('holdout,num_rejected,frame_dropped')
        marks = [app.request('GET', f'/api/overlay?step=camera&i={i}&cam=0')[1] for i in range(len(images))]
        for i, (m, row) in enumerate(zip(marks, report[1:], strict=True)):
            fields = row.split(',')
            assert m['held_out'] == (fields[7] == '1'), (i, row)
            assert m['dropped'] == (fields[9] == '1'), (i, row)
            assert m['dropped'] or len(m['rejected']) == int(fields[8]), (i, row)
            assert all(0 <= k < len(m['corners']) for k in m['rejected'])
            # A dropped frame has no pose, so no solved marks and no mean.
            assert m['has_pose'] != m['dropped'] and (m['mean_px'] is None) == m['dropped'], (i, row)
            assert bool(m['solved_points']) == m['has_pose']
        assert [i for i, m in enumerate(marks) if m['held_out']] == [3, 7, 11]
        assert len(marks[12]['rejected']) > 0 and not marks[12]['dropped']
        assert marks[13]['dropped']
    finally:
        _stop(app)


def _check_angle_plots(plots: dict, train: dict, cams: int = 1) -> None:
    """Both plots hold exactly the corners of the result's mean, summed over the cameras, inside their axes."""
    assert plots['ok'] and plots['bin_deg'] == 2 and len(plots['cams']) == cams, plots
    for key, low, high in (('angle', 0.0, 180.0), ('direction', -180.0, 180.0)):
        corners, total = 0, 0.0
        for cam in plots['cams']:
            bins = cam[key]
            assert len(bins['x']) == len(bins['mean']) == len(bins['n']) == round((high - low) / 2)
            assert bins['x'][0] == low + 1 and bins['x'][-1] == high - 1 and bins['x'] == sorted(bins['x'])
            assert all((m is None) == (n == 0) for m, n in zip(bins['mean'], bins['n'], strict=True))
            assert all(m is None or m >= 0 for m in bins['mean'])
            assert sum(bins['n']) > 0, key
            corners += sum(bins['n'])
            total += sum(m * n for m, n in zip(bins['mean'], bins['n'], strict=True) if n)
        assert corners == train['corners'], key
        assert total / corners == pytest.approx(train['mean_px'], abs=1e-5), key


def _bins_of_the_marks(app: App, frames: int, calibration: Path, cam: int = 0) -> dict[str, list[int]]:
    """Corner counts of a camera's plots, worked out again from its solved marks and its saved pinhole lens."""
    fx, fy, cx, cy = (json.loads(calibration.read_text())['value0']['intrinsics'][cam]['intrinsics'][k]
                      for k in ('fx', 'fy', 'cx', 'cy'))
    counts = {'angle': [0] * 90, 'direction': [0] * 180}
    for i in range(frames):
        marks = app.request('GET', f'/api/overlay?step=camera&i={i}&cam={cam}')[1]
        solved = dict(zip(marks['solved_ids'], marks['solved_points'], strict=True))
        for corner_id in marks['ids']:
            if corner_id not in solved:
                continue
            x, y = (solved[corner_id][0] - cx) / fx, (solved[corner_id][1] - cy) / fy
            counts['angle'][min(89, int(np.degrees(np.arctan2(np.hypot(x, y), 1.0)) / 2))] += 1
            counts['direction'][min(179, int((np.degrees(np.arctan2(x, y)) + 180) / 2))] += 1
    return counts


def test_error_by_angle_and_direction_plots_hold_the_corners_of_the_result(app: App) -> None:
    """Checklist 15c: no plots before a run; after it they are the status file's corners by angle."""
    assert app.request('GET', '/api/plots?step=camera')[0] == 404
    assert app.request('GET', '/api/plots?step=camera', token=False)[0] == 403
    for path in ('/api/plots', '/api/plots?step=other'):
        assert app.request('GET', path)[0] == 400, path
    assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
    assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
    state = app.wait_idle()
    assert state['progress']['camera_state'] == 'saved', state['progress']
    status, plots = app.request('GET', '/api/plots?step=camera')
    assert status == 200, plots
    train = json.loads((Path(state['config']['result_path']) / 'run_status.json').read_text())['train']
    _check_angle_plots(plots, train)
    assert app.request('GET', '/api/plots?step=imu')[0] == 404
    # Each corner is in the bin of where the solve puts it in the picture. The marks are rounded to 0.01 px, so
    # a corner on a bin edge may fall either side; a wrong pose or camera moves nearly all of them.
    again = _bins_of_the_marks(app, state['view']['camera']['frames'], Path(state['config']['result_path']) / 'calibration.json')
    for key in ('angle', 'direction'):
        moved = sum(abs(a - b) for a, b in zip(again[key], plots['cams'][0][key]['n'], strict=True))
        assert sum(again[key]) == train['corners'] and moved <= 0.02 * train['corners'], (key, moved)


def test_error_by_angle_plots_of_two_cameras_use_each_camera_s_own_pose(tmp_path: Path, app_frames) -> None:
    """Checklist 15c: with two cameras each has its own bins, at its own place on the rig."""
    args = ['--dataset-path', str(_stereo_dataset(tmp_path, app_frames)), '--dataset-type', 'euroc',
            '--aprilgrid', str(_aprilgrid(tmp_path)), '--result-path', str(tmp_path / 'result'),
            '--cam-types', 'pinhole', 'pinhole']
    log = tmp_path / 'app.log'
    proc = _start_app(args, log)
    app = App(proc, *_address(proc, log), log)
    try:
        assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        state = app.wait_idle()
        assert state['view']['camera'] == {'frames': len(app_frames), 'cams': 2, 'solved': True}, state['progress']
        result = Path(state['config']['result_path'])
        plots = app.request('GET', '/api/plots?step=camera')[1]
        _check_angle_plots(plots, json.loads((result / 'run_status.json').read_text())['train'], cams=2)
        for cam in (0, 1):
            again = _bins_of_the_marks(app, len(app_frames), result / 'calibration.json', cam)
            for key in ('angle', 'direction'):
                moved = sum(abs(a - b) for a, b in zip(again[key], plots['cams'][cam][key]['n'], strict=True))
                assert moved <= 0.02 * sum(again[key]), (cam, key, moved)
        # The cameras sit apart, so they do not see the grid at the same angles.
        assert plots['cams'][0]['angle']['n'] != plots['cams'][1]['angle']['n']
    finally:
        _stop(app)


def test_plots_of_two_cameras_are_those_of_the_saved_result_after_a_held_out_fit(tmp_path: Path) -> None:
    """Regression: the held-out fit moved the training poses of a two-camera run, and the app went on to draw them."""
    pairs = _pairs_with_a_wider_held_out_rig(12, 4)
    args = ['--dataset-path', str(_stereo_dataset(tmp_path, pairs)), '--dataset-type', 'euroc',
            '--aprilgrid', str(_aprilgrid(tmp_path)), '--result-path', str(tmp_path / 'result'),
            '--cam-types', 'pinhole', 'pinhole']
    log = tmp_path / 'app.log'
    proc = _start_app(args, log)
    app = App(proc, *_address(proc, log), log)
    try:
        assert app.request('POST', '/api/config', {'grid_confirmed': True, 'holdout_every': 4})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        state = app.wait_idle()
        assert state['view']['camera']['solved'], state['progress']
        status = json.loads((Path(state['config']['result_path']) / 'run_status.json').read_text())
        # Guard: the held-out pairs do not fit the saved rig, so the fit did move it.
        assert status['holdout']['mean_px'] > 2.0
        _check_angle_plots(app.request('GET', '/api/plots?step=camera')[1], status['train'], cams=2)
    finally:
        _stop(app)


# A third camera for the three-camera table: larger pictures, a longer lens, off to the other side and lower.
THIRD_OFFSET = np.array([0.06, 0.013, 0.002])   # cam2 position in the cam0 frame, m
THIRD_SIZE = (W * 3 // 2, H * 3 // 2)
THIRD_K = np.array([[1.8 * K_TRUE[0, 0], 0.0, THIRD_SIZE[0] / 2 - 4.0], [0.0, 1.8 * K_TRUE[1, 1], THIRD_SIZE[1] / 2 + 6.0],
                    [0.0, 0.0, 1.0]])


def _three_camera_dataset(tmp_path: Path, n: int) -> Path:
    """A EuRoC folder of n frames seen by cam0, cam1 (BASELINE away) and cam2 (THIRD_OFFSET away, other size and lens)."""
    tex = _board_texture()
    frames = []
    for R, t in _poses(8 * n):
        views = (_render(tex, R, t), _render(tex, R, t - BASELINE), _render(tex, R, t - THIRD_OFFSET, THIRD_K, THIRD_SIZE))
        if all(v is not None for v in views):
            frames.append(views)
        if len(frames) == n:
            break
    assert len(frames) == n, f'only {len(frames)} of {n} frames fit in all three cameras'
    dataset = _stereo_dataset(tmp_path, [(f[0], f[1]) for f in frames])
    cam0 = dataset / 'mav0' / 'cam0'
    data = dataset / 'mav0' / 'cam2' / 'data'
    data.mkdir(parents=True)
    names = [line.split(',')[1] for line in (cam0 / 'data.csv').read_text().splitlines()[1:]]
    for name, views in zip(names, frames, strict=True):
        cv2.imwrite(str(data / name), views[2])
    (data.parent / 'data.csv').write_text((cam0 / 'data.csv').read_text())
    return dataset


@pytest.mark.parametrize('options', [{}, {'reject_px': 0.3, 'holdout_every': 4}], ids=['plain', 'reject_and_holdout'])
def test_results_give_each_camera_its_error_lens_and_place(tmp_path: Path, options: dict[str, float]) -> None:
    """Checklist 15h: the camera result holds one line a camera, and the lines add up to the result's totals."""
    dataset, grid, log = _three_camera_dataset(tmp_path, 14), _aprilgrid(tmp_path), tmp_path / 'app.log'
    proc = _start_app(['--dataset-path', str(dataset), '--dataset-type', 'euroc', '--aprilgrid', str(grid),
                       '--result-path', str(tmp_path / 'result'), '--cam-types', 'pinhole', 'pinhole', 'pinhole'], log)
    app = App(proc, *_address(proc, log), log)
    try:
        assert app.request('POST', '/api/config', {'grid_confirmed': True, **options})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        state = app.wait_idle()
        assert state['progress']['camera_state'] in ('saved', 'saved_missed_limit'), state['progress']
        result = state['results']['camera']
        train, per = result['status']['train'], result['per_camera']
        assert len(per) == 3 and all(p['frames'] > 0 and p['corners'] > 0 for p in per), per
        assert sum(p['corners'] for p in per) == train['corners'], (per, train)
        assert sum(p['mean_px'] * p['corners'] for p in per) / train['corners'] == pytest.approx(train['mean_px'], abs=2e-6)
        assert [p['frames'] for p in per] == result['status']['frames_used'], (per, result['status'])
        cal = result['calibration']
        assert [c['resolution'] for c in cal['cameras']] == [[W, H], [W, H], list(THIRD_SIZE)]
        assert cal['cameras'][2]['intrinsics']['fx'] == pytest.approx(THIRD_K[0, 0], rel=0.01)
        place = np.array(cal['from_cam0_mm'])
        assert place[0] == pytest.approx([0, 0, 0], abs=1e-9)
        assert place[1] == pytest.approx(1000 * BASELINE, abs=1.5) and place[2] == pytest.approx(1000 * THIRD_OFFSET, abs=1.5), place
        assert cal['baseline_mm'] == pytest.approx(np.linalg.norm(place[1]), abs=1e-6)
    finally:
        _stop(app)


def test_a_bag_with_two_imus_lists_both_and_names_the_one_the_reader_takes(tmp_path: Path, app: App) -> None:
    """The page named the IMU topic with the most messages while the reader took the first in the bag."""
    bag = _write_motion_bag(tmp_path / 'two_imus', still_imu=True)
    info = app.request('GET', f'/api/inspect?path={bag}')[1]
    assert sorted(t['name'] for t in info['imu_topics']) == sorted([BAG_IMU_TOPIC, BAG_STILL_IMU_TOPIC]), info
    assert all(t['count'] > 0 for t in info['imu_topics']) and info['has_imu']
    # The still IMU has half the messages, so the two are told apart by more than their order.
    counts = {t['name']: t['count'] for t in info['imu_topics']}
    assert counts[BAG_STILL_IMU_TOPIC] * 2 == counts[BAG_IMU_TOPIC] and info['imu_count'] == counts[info['imu_topic']], info
    grid = _aprilgrid(tmp_path)
    read = _run_bag(bag, tmp_path / 'read', grid, ['pinhole'])
    assert f"imu_topic: {info['imu_topic']}\n" in read.stdout, read.stdout[:2000]
    other = BAG_STILL_IMU_TOPIC if info['imu_topic'] == BAG_IMU_TOPIC else BAG_IMU_TOPIC
    asked = _run_bag(bag, tmp_path / 'asked', grid, ['pinhole'], extra=('--imu-topic', other))
    assert asked.returncode == 0 and f'imu_topic: {other}\n' in asked.stdout, asked.stdout[:2000]
    assert not app.request('POST', '/api/config', {'imu_topic': '/imu data'})[1]['ok']
    assert not app.request('POST', '/api/config', {'imu_topic': 5})[1]['ok']
    assert not app.request('POST', '/api/config', {'imu_topic': 'x' * 300})[1]['ok']
    assert app.request('POST', '/api/config', {'imu_topic': BAG_IMU_TOPIC})[1]['ok']
    assert app.request('GET', '/api/state')[1]['config']['imu_topic'] == BAG_IMU_TOPIC


def test_results_read_a_damaged_report_and_a_turned_first_camera(tmp_path: Path, app: App) -> None:
    """Checklist 15h: only rows that are a report's count, and a camera's place is given in the frame of cam 0."""
    result = tmp_path / 'handmade'
    result.mkdir()
    (result / 'run_status.json').write_text(json.dumps(
        {'exit_code': 0, 'converged': True, 'frames_used': [2, 1], 'frames_usable': [2, 4],
         'train': {'corners': 300, 'mean_px': 0.2, 'rms_px': 0.3, 'median_px': 0.2, 'p90_px': 0.4}}))
    rows = ['timestamp_ns,cam_id,num_corners,num_projected,used,mean_px,max_px,holdout',
            '1,0,144,100,1,0.100000,0.5,0', '2,0,144,100,1,0.300000,0.5,0', '3,1,144,100,1,0.200000,0.5,0',
            '4,0,144,100,0,9.000000,9.5,1',          # held out: not used
            '5,0,144,inf,1,9.000000,9.5,0', '6,0,144,1e300,1,9.0,9.5,0', '7,0,144,-5,1,9.0,9.5,0',
            '8,0,144,100,1,nan,9.5,0', '9,0,144,100,1,-1.0,9.5,0', '10,0,144,100,1,0.1x,9.5,0',
            '11,abc,144,100,1,9.0,9.5,0', '12,-1,144,100,1,9.0,9.5,0', '13,99,144,100,1,9.0,9.5,0', '14, 1,144,100,1,9.0,9.5,0',
            '15,0,144,100,1', '16,0,144,100,1,9.0,9.5,0,' + 'x' * 2000]
    (result / 'per_image_reprojection.csv').write_text('\n'.join(rows) + '\n')
    # cam 0 is turned a quarter turn about z in the IMU frame, and cam 1 sits 0.1 m along the IMU's x axis from
    # it: seen from cam 0 that is along its own -y axis.
    half = float(np.sqrt(0.5))
    pose = {'qx': 0.0, 'qy': 0.0, 'qz': half, 'qw': half}
    lens = {'camera_type': 'pinhole', 'intrinsics': {'fx': 600.0, 'fy': 600.0, 'cx': 400.0, 'cy': 300.0}}
    (result / 'calibration.json').write_text(json.dumps({'value0': {
        'T_imu_cam': [{'px': 0.01, 'py': 0.02, 'pz': 0.03, **pose}, {'px': 0.11, 'py': 0.02, 'pz': 0.03, **pose}],
        'intrinsics': [lens, lens], 'resolution': [[800, 600], [800, 600]]}}))
    (result / 'calibration_cam_topics.txt').write_text('/left/image_raw\n/right/image_raw\n')
    assert app.request('POST', '/api/config', {'result_path': str(result)})[1]['ok']
    camera = app.request('GET', '/api/state')[1]['results']['camera']
    assert camera['per_camera'] == [{'frames': 2, 'corners': 200, 'mean_px': pytest.approx(0.2)},
                                    {'frames': 1, 'corners': 100, 'mean_px': pytest.approx(0.2)}], camera['per_camera']
    assert camera['topics'] == ['/left/image_raw', '/right/image_raw']
    # The lowest share of usable frames a camera solved on is shown and is not a gate.
    (used,) = [r for r in camera['grade']['rows'] if r['name'] == 'Frames used']
    assert used['value'] == pytest.approx(25.0) and used['grade'] == 'info' and camera['grade']['pass'], camera['grade']
    assert camera['folder'].rstrip('/') == str(result)
    assert {'0', '1'} <= set(app.request('GET', '/api/report')[1]['cams'])
    # One over-long line gives no rows. This holds with or without the 32 MB limit, which only bounds memory.
    (result / 'per_image_reprojection.csv').write_text('x' * (33 * 1024 * 1024))
    assert app.request('GET', '/api/report')[1]['cams'] == {}
    place = np.array(camera['calibration']['from_cam0_mm'])
    assert place[0] == pytest.approx([0, 0, 0], abs=1e-9) and place[1] == pytest.approx([0, -100, 0], abs=1e-6), place

    # A report without the columns of one, and a position no number can hold, give no lines instead of wrong ones.
    (result / 'per_image_reprojection.csv').write_text('a,b,c\n1,2,3\n')
    calib = json.loads((result / 'calibration.json').read_text())
    calib['value0']['T_imu_cam'][1]['px'] = 1e306
    (result / 'calibration.json').write_text(json.dumps(calib))
    assert app.request('POST', '/api/config', {'result_path': str(tmp_path)})[1]['ok']
    assert app.request('POST', '/api/config', {'result_path': str(result)})[1]['ok']
    camera = app.request('GET', '/api/state')[1]['results']['camera']
    assert camera['per_camera'] is None and camera['calibration'] is None, camera


CAMERA_PRESSES = ('load_dataset', 'detect_corners', 'init_cam_intr', 'init_cam_poses', 'init_cam_extr', 'init_opt',
                  *['optimize'] * 30, 'save_calib')


def _press(app: App, step: str, button: str) -> dict[str, Any]:
    """One "Single steps" press, waited for; the state after it."""
    status, reply = app.request('POST', '/api/run', {'step': f'press:{step}:{button}'})
    assert status == 200, (button, reply)
    state = app.wait_idle()
    assert state['progress']['what'] == f'press:{step}:{button}', state['progress']
    return state


def test_single_steps_of_the_camera_tab_are_the_buttons_of_the_calibrator(tmp_path: Path, app: App) -> None:
    """Checklist 15f: each press from the page is one --gui-press button; the chain saves the same calibration."""
    state = app.request('GET', '/api/state')[1]
    assert state['single']['camera'] == ['load_dataset', 'detect_corners', 'init_cam_intr', 'init_cam_poses',
                                         'init_cam_extr', 'init_opt', 'optimize', 'save_calib', 'compute_vign']
    assert state['single']['imu'] == ['load_dataset', 'detect_corners', 'init_cam_poses', 'init_cam_imu', 'init_opt',
                                      'optimize', 'save_calib']
    assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
    for name in ('press:camera:run_all', 'press:camera:nothing', 'press:imu:init_mocap', 'press:other:optimize',
                 'press:camera', 'press::optimize'):
        status, reply = app.request('POST', '/api/run', {'step': name})
        assert status == 409 and 'unknown step' in reply['error'], (name, reply)

    # Before load_dataset there is no calibrator to press a button of.
    state = _press(app, 'camera', 'optimize')
    progress = state['progress']
    assert progress['job'] == 'failed' and progress['press'] == {'step': 'camera', 'button': 'optimize', 'state': 'failed'}
    assert 'press load_dataset first' in progress['press_error'] and progress['last_error'] == '', progress
    assert progress['camera_state'] == 'not_run' and state['view']['camera'] is None

    for button in CAMERA_PRESSES:
        state = _press(app, 'camera', button)
        progress = state['progress']
        assert progress['job'] == 'done' and progress['press'] == {'step': 'camera', 'button': button, 'state': 'done'}, progress
        # A press grades nothing: the step is never running, saved or failed because of it.
        assert progress['camera_state'] == 'not_run' and progress['imu_state'] == 'not_run', progress
    assert state['view']['camera'] == {'frames': 12, 'cams': 1, 'solved': True}, state['view']
    # save_calib writes no status file, so the page has no result to show.
    assert state['results'] == {'camera': None, 'imu': None}, state['results']
    result = Path(state['config']['result_path'])
    assert not (result / 'run_status.json').exists()

    dataset, grid = Path(state['config']['dataset_path']), Path(state['config']['aprilgrid_path'])
    gui = _run_gui(dataset, tmp_path / 'pressed', grid, ['pinhole'], CAMERA_PRESSES)
    assert gui.returncode == 0, gui.stdout[-2000:] + gui.stderr[-2000:]
    assert (result / 'calibration.json').read_bytes() == (tmp_path / 'pressed' / 'calibration.json').read_bytes()

    # The calibrator the presses solved is this session's camera step for "Fit vignette" too.
    assert app.request('POST', '/api/run', {'step': 'vignette'})[0] == 200
    assert app.wait_idle()['progress']['vignette_state'] == 'done'
    # compute_vign from the panel is the vignette job: its curves reach the plot.
    state = _press(app, 'camera', 'compute_vign')
    assert state['progress']['press']['state'] == 'done' and state['progress']['vignette_state'] == 'done'
    assert len(app.request('GET', '/api/plots?step=camera')[1]['vignette']) == 1

    # A press on a calibrator made with other settings is refused: it would save into the folder before.
    other = result.parent / 'other_result'
    other.mkdir()
    assert app.request('POST', '/api/config', {'result_path': str(other)})[1]['ok']
    status, reply = app.request('POST', '/api/run', {'step': 'press:camera:save_calib'})
    assert status == 409 and 'the settings changed; press load_dataset again' in reply['error'], reply
    assert not (other / 'calibration.json').exists()
    assert app.request('POST', '/api/config', {'result_path': str(result)})[1]['ok']
    # load_dataset is refused as RUN ALL is when the lens terms and the lens model do not go together.
    assert app.request('POST', '/api/config', {'radtan8_terms': 4})[1]['ok']
    status, reply = app.request('POST', '/api/run', {'step': 'press:camera:load_dataset'})
    assert status == 409 and 'Lens terms 4' in reply['error'], reply
    assert app.request('POST', '/api/config', {'radtan8_terms': 8})[1]['ok']

    # RUN ALL after presses starts again and grades as always, and the panel forgets the last press.
    assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
    state = app.wait_idle()
    assert state['progress']['camera_state'] == 'saved' and state['results']['camera']['grade']['pass'], state['progress']
    assert state['progress']['press'] is None
    history = len(state['progress']['history'])
    assert history > 0

    # A press after a graded step: the step reads not run, its saved result stays, its plot gains the press.
    assert _press(app, 'camera', 'init_opt')['progress']['press']['state'] == 'done'
    state = _press(app, 'camera', 'optimize')
    progress = state['progress']
    assert progress['press']['state'] == 'done' and progress['camera_state'] == 'not_run', progress
    assert progress['step'] == 'camera' and len(progress['history']) == history + 1, progress['history']
    assert state['results']['camera']['grade']['pass']


def test_single_steps_of_the_imu_tab_save_a_result_the_page_shows(tmp_path: Path, late_bag: Path) -> None:
    """Checklist 15f: tab 2's buttons one at a time give a saved camera + IMU result, shown as one on disk."""
    app = _imu_app(tmp_path, late_bag, -VIEW_IMAGE_LATE_NS)
    try:
        state = _press(app, 'imu', 'detect_corners')
        assert state['progress']['press']['state'] == 'failed' and 'press load_dataset first' in state['progress']['press_error']
        for button in ('load_dataset', 'detect_corners', 'init_cam_poses', 'init_cam_imu', 'init_opt', 'optimize'):
            state = _press(app, 'imu', button)
            assert state['progress']['press'] == {'step': 'imu', 'button': button, 'state': 'done'}, state['progress']
            assert state['progress']['imu_state'] == 'not_run' and state['results']['imu'] is None, state['progress']
        assert state['view']['imu']['solved'] and state['view']['camera'] is None, state['view']
        plots = app.request('GET', '/api/plots?step=imu')[1]
        assert any(v is not None for v in plots['imu']['accel']['fit'][0])
        state = _press(app, 'imu', 'save_calib')
        assert state['progress']['press']['state'] == 'done' and state['progress']['imu_state'] == 'not_run'
        # The saved result is read from its files, as one made before this session.
        assert state['results']['imu']['status']['converged'] is True, state['results']['imu']
        assert abs(state['results']['imu']['status']['cam_time_offset_ns'] + VIEW_IMAGE_LATE_NS) < 1_000_000
    finally:
        _stop(app)


def test_vignette_job_fits_the_camera_step_of_this_session(app: App) -> None:
    """Checklist 15e: "Fit vignette" gives each camera's curve and its PNG file, and changes no result or state."""
    assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
    status, reply = app.request('POST', '/api/run', {'step': 'vignette'})
    assert status == 409 and 'run the camera step in this session first' in reply['error'], reply
    assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
    state = app.wait_idle()
    assert state['progress']['camera_state'] == 'saved' and state['progress']['vignette_state'] == 'none'
    assert 'vignette' not in app.request('GET', '/api/plots?step=camera')[1]
    result = Path(state['config']['result_path'])
    kept = {name: (result / name).read_bytes() for name in ('calibration.json', 'run_status.json')}
    before = {k: state['progress'][k] for k in ('camera_state', 'imu_state', 'stopped_reason', 'history', 'last_error')}
    view = state['view']

    assert app.request('POST', '/api/run', {'step': 'vignette'})[0] == 200
    state = app.wait_idle()
    progress = state['progress']
    assert progress['job'] == 'done' and progress['what'] == 'vignette' and progress['vignette_state'] == 'done', progress
    assert {k: progress[k] for k in before} == before
    # The pictures and marks are the same view; only the vignette changed.
    assert state['view'] == {**view, 'vignette_id': view['vignette_id'] + 1}, state['view']
    assert {name: (result / name).read_bytes() for name in kept} == kept
    assert (result / 'vingette_0.png').stat().st_size > 0
    plots = app.request('GET', '/api/plots?step=camera')[1]
    assert plots['ok'] and len(plots['cams']) == 1 and len(plots['vignette']) == 1, plots.keys()
    curve = plots['vignette'][0]
    sampled = [v for v, n in zip(curve['value'], curve['n'], strict=True) if n > 0]
    # The board's white squares are equally bright everywhere in the rendered frames: a flat curve near 1.
    assert len(curve['value']) > 100 and len(sampled) > 50 and sum(curve['n']) > 500, (len(sampled), sum(curve['n']))
    assert all(v is not None and 0.5 < v < 1.5 for v in sampled), (min(sampled), max(sampled))

    # A fit that cannot write its PNG files fails, shows no curves and leaves the steps as they were.
    png = result / 'vingette_0.png'
    png.unlink()
    png.mkdir()   # a folder of that name: the picture cannot be written
    assert app.request('POST', '/api/run', {'step': 'vignette'})[0] == 200
    state = app.wait_idle()
    png.rmdir()
    progress = state['progress']
    assert progress['job'] == 'failed' and progress['vignette_state'] == 'failed', progress
    assert progress['vignette_error'].startswith('ERROR') and {k: progress[k] for k in before} == before, progress
    assert 'vignette' not in app.request('GET', '/api/plots?step=camera')[1]
    assert app.request('POST', '/api/run', {'step': 'vignette'})[0] == 200
    assert app.wait_idle()['progress']['vignette_state'] == 'done'
    assert len(app.request('GET', '/api/plots?step=camera')[1]['vignette']) == 1

    # A change of the result folder leaves the camera step of the folder before: no fit into that folder.
    other = result.parent / 'other_result'
    other.mkdir()
    assert app.request('POST', '/api/config', {'result_path': str(other)})[1]['ok']
    assert app.request('POST', '/api/run', {'step': 'vignette'})[0] == 409
    assert app.request('POST', '/api/config', {'result_path': str(result)})[1]['ok']

    # The next camera step drops the curves with the views.
    assert app.request('POST', '/api/run', {'step': 'camera'})[0] == 200
    state = app.wait_idle()
    assert state['progress']['vignette_state'] == 'none'
    assert 'vignette' not in app.request('GET', '/api/plots?step=camera')[1]


def test_error_by_angle_plots_leave_out_what_the_solve_left_out(tmp_path: Path, app_frames) -> None:
    """Checklist 15c: held-out frames, rejected corners and a dropped frame are not counted."""
    few, many = _outlier_frames()
    images = [f[0] for f in app_frames] + [few, many]
    args = ['--dataset-path', str(_mono_dataset(tmp_path, images)), '--dataset-type', 'euroc',
            '--aprilgrid', str(_aprilgrid(tmp_path)), '--result-path', str(tmp_path / 'result'), '--cam-types', 'pinhole']
    log = tmp_path / 'app.log'
    proc = _start_app(args, log)
    app = App(proc, *_address(proc, log), log)
    try:
        assert app.request('POST', '/api/config', {'grid_confirmed': True, 'holdout_every': 4, 'reject_px': 2.0})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        state = app.wait_idle()
        status = json.loads((Path(state['config']['result_path']) / 'run_status.json').read_text())
        marks = [app.request('GET', f'/api/overlay?step=camera&i={i}&cam=0')[1] for i in range(len(images))]
        # Each rule has something to leave out, or the test proves nothing.
        assert any(m['held_out'] and m['has_pose'] for m in marks)
        assert any(m['rejected'] and m['has_pose'] and not m['held_out'] for m in marks)
        assert any(not m['has_pose'] and m['corners'] for m in marks)
        assert status['holdout']['corners'] > 0
        _check_angle_plots(app.request('GET', '/api/plots?step=camera')[1], status['train'])
    finally:
        _stop(app)


def test_image_view_of_a_failed_step_has_no_solved_points(tmp_path: Path) -> None:
    """A step that fails after detection shows its corners, and nothing the stopped solve left."""
    args = ['--dataset-path', str(_mono_dataset(tmp_path, _shuffled_frames(6))), '--dataset-type', 'euroc',
            '--aprilgrid', str(_aprilgrid(tmp_path)), '--result-path', str(tmp_path / 'result'), '--cam-types', 'pinhole']
    log = tmp_path / 'app.log'
    proc = _start_app(args, log)
    app = App(proc, *_address(proc, log), log)
    try:
        assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        state = app.wait_idle()
        assert state['progress']['camera_state'] == 'failed', state['progress']
        assert state['view']['camera'] == {'frames': 6, 'cams': 1, 'solved': False}, state['view']
        marks = app.request('GET', '/api/overlay?step=camera&i=0&cam=0')[1]
        assert len(marks['corners']) > 0 and not marks['solved_points'] and marks['mean_px'] is None
        assert not marks['has_pose'] and not marks['solved']
        assert app.raw('/api/frame?i=0&cam=0')[0] == 200
    finally:
        _stop(app)


RIGHT_LATE_NS = 54_000_000   # what the right camera's stamps lag in the unsynchronised underwater recording


def _bag_app(tmp_path: Path, bag: Path, lens: str = 'pinhole') -> App:
    """The app on a two-camera bag, with the grid not confirmed."""
    log = tmp_path / 'app.log'
    proc = _start_app(['--dataset-path', str(bag), '--dataset-type', 'bag2', '--aprilgrid', str(_aprilgrid(tmp_path)),
                       '--result-path', str(tmp_path / 'result'), '--cam-types', lens, lens], log)
    return App(proc, *_address(proc, log), log)


def test_preview_shows_pictures_pairing_and_imu_before_detection(tmp_path: Path, app_frames) -> None:
    """A preview needs no confirmed grid, draws no marks, writes nothing and counts the frames both cameras have."""
    def late(frame: int, topic: str, msg: Any) -> None:
        if topic == BAG_TOPICS[1] and frame % 3 == 0:
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec + RIGHT_LATE_NS
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)

    n, apart = len(app_frames), len(range(0, len(app_frames), 3))
    app = _bag_app(tmp_path, _write_bag(tmp_path / 'late_right', app_frames, tamper=late))
    try:
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 409
        assert app.request('POST', '/api/run', {'step': 'preview'})[0] == 200
        state = app.wait_idle()
        assert state['progress']['job'] == 'done', state['progress']
        assert state['progress']['camera_state'] == state['progress']['imu_state'] == 'not_run'
        view = state['view']
        assert view['preview'] and view['paired_frames'] == n - apart, view
        assert view['camera'] == view['imu'] == {'frames': n + apart, 'cams': 2, 'solved': False}
        shown = [[app.raw(f'/api/frame?i={i}&cam={cam}')[0] == 200 for cam in (0, 1)] for i in range(n + apart)]
        assert sum(all(pair) for pair in shown) == n - apart and all(any(pair) for pair in shown), shown
        marks = app.request('GET', '/api/overlay?step=camera&i=0&cam=0')[1]
        assert not marks['corners'] and not marks['first_guess'] and not marks['solved_points']
        imu = app.request('GET', '/api/plots?step=imu')[1]['imu']
        assert len(imu['t']) == n and imu['accel']['raw'][2] == [9.81] * n
        assert all(v is None for axis in imu['gyro']['fit'] for v in axis)
        assert not list((tmp_path / 'result').glob('*'))
        # Another choice of cameras is another load: the pictures of this one go.
        assert app.request('POST', '/api/config', {'cam_topics': [BAG_TOPICS[0]], 'cam_types': ['pinhole']})[1]['ok']
        view = app.request('GET', '/api/state')[1]['view']
        assert not view['preview'] and view['camera'] is None and view['paired_frames'] is None, view
        assert app.raw('/api/frame?i=0&cam=0')[0] == 404
    finally:
        _stop(app)


def test_run_all_after_a_preview_reads_the_recording_once(tmp_path: Path, app_frames) -> None:
    """RUN ALL takes over the previewed recording, and its files are those of --no-gui."""
    bag = _write_bag(tmp_path / 'pairs', app_frames)
    cli = _run_bag(bag, tmp_path / 'cli', _aprilgrid(tmp_path), ['pinhole', 'pinhole'])
    assert cli.returncode == 0, cli.stderr[-2000:]
    app = _bag_app(tmp_path, bag)
    try:
        assert app.request('POST', '/api/run', {'step': 'preview'})[0] == 200
        assert app.wait_idle()['view']['paired_frames'] == len(app_frames)
        # The grid is not part of the recording, so settling it keeps the preview.
        assert app.request('POST', '/api/config', {'grid_confirmed': True, 'continue_to_imu': False})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        state = app.wait_idle()
        assert state['progress']['camera_state'] == 'saved', state['progress']
        assert not state['view']['preview'] and state['view']['camera']['solved'], state['view']
        log = (tmp_path / 'app.log').read_text()
        assert log.count('Total messages processed') == 1 and 'already loaded by the preview' in log, log[-3000:]
        for name in ('calibration.json', 'per_image_reprojection.csv', 'run_status.json'):
            assert (tmp_path / 'result' / name).read_bytes() == (tmp_path / 'cli' / name).read_bytes(), name
        # A preview of the recording whose result is on show keeps the marks.
        assert app.request('POST', '/api/run', {'step': 'preview'})[0] == 200
        assert app.wait_idle()['view']['camera']['solved']
        # The preview was handed over once, so a second run reads the recording again.
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        app.wait_idle()
        assert (tmp_path / 'app.log').read_text().count('Total messages processed') == 2
    finally:
        _stop(app)


def test_preview_holds_the_large_run_lock_only_with_its_recording(tmp_path: Path, app_frames,
                                                                  monkeypatch: pytest.MonkeyPatch) -> None:
    """The lock goes with the previewed recording: to a run that takes it over, or away when it is dropped."""
    lock = _large_run_env(monkeypatch, tmp_path / 'lockdir')
    app = _bag_app(tmp_path, _write_bag(tmp_path / 'pairs', app_frames))

    def run(step: str) -> dict[str, Any]:
        status, reply = app.request('POST', '/api/run', {'step': step})
        assert status == 200, reply
        return app.wait_idle()

    try:
        assert app.request('POST', '/api/config', {'grid_confirmed': True, 'continue_to_imu': False})[1]['ok']
        assert run('preview')['view']['preview'] and _lock_is_held(lock)
        one = {'cam_topics': [BAG_TOPICS[0]], 'cam_types': ['pinhole']}
        assert app.request('POST', '/api/config', one)[1]['ok']
        assert not _lock_is_held(lock)
        assert run('preview')['view']['preview'] and _lock_is_held(lock)
        assert run('all')['progress']['camera_state'] == 'saved' and _lock_is_held(lock)
        # Without a grid neither calibrator can be made, and the previewed recording is let go.
        two = {'cam_topics': [], 'cam_types': ['pinhole', 'pinhole']}
        assert app.request('POST', '/api/config', two)[1]['ok']
        (tmp_path / 'aprilgrid.json').rename(tmp_path / 'moved.json')
        for step in ('all', 'imu'):
            assert run('preview')['view']['preview'] and _lock_is_held(lock), step
            state = run(step)
            assert state['progress']['job'] == 'failed' and state['view']['camera'] is None, (step, state)
            assert not _lock_is_held(lock), step
    finally:
        _stop(app)


def test_first_guess_marks_show_the_solved_lens_after_a_run(tmp_path: Path) -> None:
    """After RUN ALL the first-guess marks lie on the corners, and the files are those of --no-gui.

    The first guess has no distortion, so on this fisheye set its marks start several px off.
    """
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, _fisheye_frames(30, 330.0, 4))
    assert _run(dataset, tmp_path / 'cli', grid, ['pinhole-radtan8']).returncode == 0
    args = ['--dataset-path', str(dataset), '--dataset-type', 'euroc', '--aprilgrid', str(grid),
            '--result-path', str(tmp_path / 'result'), '--cam-types', 'pinhole-radtan8']
    log = tmp_path / 'app.log'
    proc = _start_app(args, log)
    app = App(proc, *_address(proc, log), log)

    def gap_p90() -> float:
        """90th percentile, over the frames with a first guess, of a corner's distance to its own mark."""
        gaps = []
        for i in range(app.request('GET', '/api/state')[1]['view']['camera']['frames']):
            marks = app.request('GET', f'/api/overlay?step=camera&i={i}&cam=0')[1]
            if marks['first_guess'] and marks['corners']:
                guess = np.array(marks['first_guess'])
                gaps += [float(np.linalg.norm(guess[k] - np.array(c))) for k, c in zip(marks['ids'], marks['corners'])]
        assert len(gaps) > 500, len(gaps)
        return float(np.percentile(gaps, 90))

    try:
        assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        state = app.wait_idle()
        assert state['progress']['camera_state'] == 'saved', state['progress']
        after = gap_p90()
        assert after < 0.5, after
        for name in ('calibration.json', 'per_image_reprojection.csv', 'run_status.json', 'calib-cam_init_poses.cereal'):
            assert (tmp_path / 'result' / name).read_bytes() == (tmp_path / 'cli' / name).read_bytes(), name
        # The marks of the same frames with the lens the run started from, or the bound above proves nothing.
        for button in ('init_cam_intr', 'init_cam_poses'):
            _press(app, 'camera', button)
        assert gap_p90() > 3.0
    finally:
        _stop(app)


# Each image is stamped 20 ms late, which moves a mark by up to 7 px at this motion's speed, and the images start
# 60 ms before the IMU, so the first frames are left out of the solve.
VIEW_IMAGE_LATE_NS = 20_000_000
VIEW_FRAME_HZ = 20
# Drop corners above this many px: on app_frames and on late_bag the rejected set does not settle.
REJECT_UNSETTLED = 0.35


@pytest.fixture(scope='module')
def late_bag(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return _write_motion_bag(tmp_path_factory.mktemp('view') / 'late', IMU_IN_CAMERA, VIEW_IMAGE_LATE_NS, imu_skip=12,
                             frame_hz=VIEW_FRAME_HZ, imu_noise=0.1)


@pytest.fixture(scope='module')
def late_bag_corners() -> list[np.ndarray]:
    """Where the grid corners really are in each frame of late_bag, in pixels."""
    tex = _board_texture()
    times = [k / VIEW_FRAME_HZ for k in range(int(12.0 * VIEW_FRAME_HZ))]
    return [_corner_pixels(*_motion_pose(t))[1] for t in times if _render(tex, *_motion_pose(t)) is not None]


def _imu_app(tmp_path: Path, bag_path: Path, offset_ns: int) -> App:
    """basalt_calibrate_imu as the app, on a camera result that holds offset_ns."""
    grid, result = _camera_stage(bag_path, tmp_path, offset_ns)
    log = tmp_path / 'imu_app.log'
    proc = _start_app(['--dataset-path', str(bag_path), '--dataset-type', 'bag2', '--aprilgrid', str(grid),
                       '--result-path', str(result), '--gyro-noise-std', '0.0005', '--accel-noise-std', '0.02',
                       '--opt-cam-time-offset'], log, binary=IMU_BINARY)
    app = App(proc, *_address(proc, log), log)
    assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
    return app


def _off_a_corner(points: list[list[float]], corners: npt.NDArray[np.float64]) -> float:
    """Largest distance from a mark to the nearest real grid corner, px."""
    d = np.linalg.norm(np.asarray(points)[:, None, :] - corners[None, :, :], axis=2)
    return float(d.min(axis=1).max())


LATE_BAG_IMU_SKIP = 12   # IMU samples left out at the start of late_bag
LATE_BAG_IMU_HZ = 200


def _check_motion_plots(app: App, frames: int) -> None:
    """Checklist 15d: tab 2's plots hold the IMU readings and, beside them, what the solved motion gives.

    late_bag is made from a known motion, so the fitted values are compared with that motion itself: gravity
    left out, the wrong frame or the wrong time for a sample show as an error many times the limit. The bag's
    IMU has no bias, so a solved bias that is not put back on would pass.
    """
    assert app.request('GET', '/api/plots?step=imu', token=False)[0] == 403
    status, plots = app.request('GET', '/api/plots?step=imu')
    assert status == 200 and plots['ok'], plots
    imu, pose = plots['imu'], plots['pose']
    # Time 0 is the first IMU reading, which is sample LATE_BAG_IMU_SKIP of the motion.
    first_s = LATE_BAG_IMU_SKIP / LATE_BAG_IMU_HZ
    n = int(12.0 * LATE_BAG_IMU_HZ) - LATE_BAG_IMU_SKIP
    assert len(imu['t']) == n and imu['t'][0] == 0 and imu['t'] == sorted(imu['t'])
    assert imu['t'][-1] == pytest.approx((n - 1) / LATE_BAG_IMU_HZ, abs=1e-6)
    truth = [_imu_sample(t + first_s, IMU_IN_CAMERA) for t in imu['t']]
    for key, column, raw_limit, fit_limit in (('accel', 1, 0.05, MOTION_ACCEL_FIT), ('gyro', 0, 0.003, MOTION_GYRO_FIT)):
        for axis in range(3):
            raw, fit = imu[key]['raw'][axis], imu[key]['fit'][axis]
            assert len(raw) == len(fit) == n and None not in raw, (key, axis)
            want = np.array([sample[column][axis] for sample in truth])
            assert np.abs(np.array(raw) - want).max() < raw_limit, (key, axis)
            have = [i for i, v in enumerate(fit) if v is not None]
            # Where the motion has values they are one stretch, over nearly all of the recording.
            assert have == list(range(have[0], have[-1] + 1)) and len(have) > 0.95 * n, (key, axis, len(have))
            assert np.abs(np.array([fit[i] for i in have]) - want[have]).max() < fit_limit, (key, axis)

    # One position for each image. The image stamps are VIEW_IMAGE_LATE_NS late, which the solve finds.
    assert len(pose['t']) == len(pose['rotation_error_deg']) == frames
    late_s = VIEW_IMAGE_LATE_NS * 1e-9
    seen = {'measured': 0, 'fit': 0}
    for i, t in enumerate(pose['t']):
        want = _imu_in_board(t + first_s - late_s, IMU_IN_CAMERA)[1]
        for key, limit in (('measured', MOTION_POSITION_MEASURED), ('fit', MOTION_POSITION_FIT)):
            p = [pose[key][axis][i] for axis in range(3)]
            assert (p[0] is None) == (p[1] is None) == (p[2] is None), (key, i)
            if p[0] is not None:
                seen[key] += 1
                assert np.abs(np.array(p) - want).max() < limit, (key, i, p, want)
        both = pose['measured'][0][i] is not None and pose['fit'][0][i] is not None
        error = pose['rotation_error_deg'][i]
        assert (error is not None) == both and (error is None or 0 <= error < MOTION_ROTATION_DEG), (i, error)
    assert seen['measured'] == frames, seen
    # The images start before the IMU: the motion has no value for those frames, as in the image view.
    assert pose['fit'][0][0] is None and frames - 12 < seen['fit'] < frames, seen


# Largest distance allowed between a value of the plots and the true motion of late_bag. Measured 2026-12-26:
# accel 0.019 m/s^2, gyro 0.0009 rad/s, position from the grid 0.020 m, fitted position 0.00095 m, 0.87 degrees.
MOTION_ACCEL_FIT, MOTION_GYRO_FIT = 0.03, 0.0015                # m/s^2, rad/s
MOTION_POSITION_MEASURED, MOTION_POSITION_FIT = 0.03, 0.0015    # m
MOTION_ROTATION_DEG = 1.5


def test_imu_image_view_gives_the_marks_of_the_solve(tmp_path: Path, late_bag: Path,
                                                     late_bag_corners: list[np.ndarray]) -> None:
    """Checklist 15b: tab 2 shows the solved points at the time the solver read, for the frames it solved."""
    app = _imu_app(tmp_path, late_bag, -VIEW_IMAGE_LATE_NS)
    try:
        assert app.request('GET', '/api/overlay?step=imu&i=0&cam=0')[0] == 404
        assert app.request('GET', '/api/plots?step=imu')[0] == 404
        assert app.request('POST', '/api/run', {'step': 'imu'})[0] == 200
        state = app.wait_idle()
        assert state['progress']['imu_state'] == 'saved', state['progress']
        n = len(late_bag_corners)
        assert state['view']['imu'] == {'frames': n, 'cams': 1, 'solved': True}, state['view']
        assert state['view']['camera'] is None
        status = json.loads((Path(state['config']['result_path']) / 'run_status_imu.json').read_text())
        assert abs(status['cam_time_offset_ns'] + VIEW_IMAGE_LATE_NS) < 1_000_000, status

        marks = [app.request('GET', f'/api/overlay?step=imu&i={i}&cam=0')[1] for i in range(n)]
        total, corners = 0.0, 0
        for i, m in enumerate(marks):
            assert m['ok'] and m['solved'] and not m['held_out'] and not m['dropped'] and not m['rejected'], i
            assert _off_a_corner(m['corners'], late_bag_corners[i]) < 1.0, i
            assert bool(m['solved_points']) == m['has_pose'] and (m['mean_px'] is not None) == m['has_pose'], i
            if m['has_pose']:
                # Without the time offset the points sit up to 7 px from the corners.
                assert _off_a_corner(m['solved_points'], late_bag_corners[i]) < 1.0, i
                total += m['mean_px'] * len(m['corners'])
                corners += len(m['corners'])
        # The frames with solved points are the frames the status file counts.
        assert corners == status['corners'], (corners, status)
        assert total / corners == pytest.approx(status['mean_px'], abs=1e-3)
        # The images start before the IMU: those frames were not solved, and say so.
        assert not marks[0]['has_pose'] and not marks[1]['has_pose'] and marks[n // 2]['has_pose']
        assert 0 < sum(not m['has_pose'] for m in marks) < 12
        assert app.raw('/api/frame?i=0&cam=0')[0] == 200
        _check_motion_plots(app, n)

        # A second run drops the first run's marks: the view changes three times (dropped, corners ready,
        # solved), not twice. That the drop comes before the load is not tested.
        view_id = state['view']['id']
        assert app.request('POST', '/api/run', {'step': 'imu'})[0] == 200
        state = app.wait_idle()
        assert state['view']['id'] == view_id + 3, state['view']
        assert state['view']['imu'] == {'frames': n, 'cams': 1, 'solved': True}, state['progress']
    finally:
        _stop(app)


def test_imu_image_view_of_a_cancelled_solve_has_no_solved_points(tmp_path: Path, late_bag: Path) -> None:
    """A step cancelled while it solves shows its corners and nothing of the solve that stopped part way."""
    # From an offset of 0 the solve needs many steps, so it cannot end before the cancel arrives.
    app = _imu_app(tmp_path, late_bag, 0)
    try:
        assert app.request('POST', '/api/run', {'step': 'imu'})[0] == 200
        deadline = time.monotonic() + RUN_WAIT_S
        while True:
            state = app.request('GET', '/api/state')[1]
            if state['progress']['step'] == 'imu' and len(state['progress']['history']) >= 2:
                break
            assert state['running'], f'the step ended before it could be cancelled: {state["progress"]}'
            assert time.monotonic() < deadline
            time.sleep(0.02)
        app.request('POST', '/api/cancel', {})
        state = app.wait_idle()
        assert state['progress']['imu_state'] == 'cancelled', state['progress']
        assert state['view']['imu'] is not None and not state['view']['imu']['solved'], state['view']
        frame = state['view']['imu']['frames'] // 2
        marks = app.request('GET', f'/api/overlay?step=imu&i={frame}&cam=0')[1]
        assert len(marks['corners']) > 0 and not marks['solved_points'] and not marks['has_pose']
        # 15d: the plots show the readings alone, with nothing of the solve that stopped.
        plots = app.request('GET', '/api/plots?step=imu')[1]
        assert plots['ok'] and len(plots['imu']['t']) > 2000 and plots['pose']['t'] == [], plots['pose']
        for key in ('accel', 'gyro'):
            assert all(None not in axis for axis in plots['imu'][key]['raw'])
            assert all(set(axis) == {None} for axis in plots['imu'][key]['fit'])
    finally:
        _stop(app)


def test_imu_image_view_shows_a_solve_that_did_not_converge(tmp_path: Path, app_frames) -> None:
    """Exit 2 keeps its result for SAVE, so the view shows where that solve puts the grid."""
    # The bag's IMU says the camera stands still while the poses move; with tiny noise values the solve cannot
    # settle, as in test_imu_stage_unconverged_optimize_stops_the_presses.
    bag_path = _write_bag(tmp_path / 'two_cams', app_frames)
    grid, result = _aprilgrid(tmp_path), tmp_path / 'result'
    assert _run_bag(bag_path, result, grid, ['pinhole'], BAG_TOPICS[:1]).returncode == 0
    log = tmp_path / 'imu_app.log'
    proc = _start_app(['--dataset-path', str(bag_path), '--dataset-type', 'bag2', '--aprilgrid', str(grid),
                       '--result-path', str(result), '--cam-topics', BAG_TOPICS[0], '--gyro-noise-std', '1e-6',
                       '--accel-noise-std', '1e-6'], log, binary=IMU_BINARY)
    app = App(proc, *_address(proc, log), log)
    try:
        assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'imu'})[0] == 200
        state = app.wait_idle()
        assert state['progress']['imu_state'] == 'finished_not_saved', state['progress']
        assert state['view']['imu'] is not None and state['view']['imu']['solved'], state['view']
        marks = [app.request('GET', f'/api/overlay?step=imu&i={i}&cam=0')[1] for i in range(len(app_frames))]
        assert any(m['has_pose'] for m in marks)
        assert all(bool(m['solved_points']) == m['has_pose'] for m in marks)
        # 15f: a press replaces what SAVE would keep, so the offer is withdrawn with the step's state.
        state = _press(app, 'imu', 'load_dataset')
        assert state['progress']['press']['state'] == 'done' and state['progress']['imu_state'] == 'not_run'
        status, reply = app.request('POST', '/api/run', {'step': 'save'})
        assert status == 409 and 'no unsaved camera + IMU result' in reply['error'], reply
    finally:
        _stop(app)


def test_run_all_shows_both_steps_on_one_recording(tmp_path: Path, late_bag: Path) -> None:
    """RUN ALL through both steps: each tab has its marks, and the camera step's stay when the IMU step starts."""
    log = tmp_path / 'app.log'
    proc = _start_app(['--dataset-path', str(late_bag), '--dataset-type', 'bag2', '--aprilgrid',
                       str(_aprilgrid(tmp_path)), '--result-path', str(tmp_path / 'result'), '--cam-types', 'pinhole',
                       '--gyro-noise-std', '0.0005', '--accel-noise-std', '0.02'], log)
    app = App(proc, *_address(proc, log), log)
    try:
        assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        state = app.wait_idle()
        assert state['progress']['camera_state'] == 'saved', state['progress']
        assert state['progress']['imu_state'] in ('saved', 'finished_not_saved'), state['progress']
        assert state['view']['camera'] == state['view']['imu'], state['view']
        assert state['view']['imu']['solved'] and state['view']['imu']['frames'] > 100
        frame = state['view']['imu']['frames'] // 2
        camera = app.request('GET', f'/api/overlay?step=camera&i={frame}&cam=0')[1]
        imu = app.request('GET', f'/api/overlay?step=imu&i={frame}&cam=0')[1]
        assert camera['corners'] == imu['corners'] and camera['has_pose'] and imu['has_pose']
        assert camera['solved_points'] != imu['solved_points']

        # The IMU step again, on the recording the camera step holds: its own old marks are dropped (three
        # changes: dropped, corners ready, solved) and the camera step's stay.
        view_id = state['view']['id']
        assert app.request('POST', '/api/run', {'step': 'imu'})[0] == 200
        state = app.wait_idle()
        assert state['view']['id'] == view_id + 3, state['view']
        assert state['view']['camera'] == state['view']['imu'] and state['view']['imu']['solved'], state['view']
        assert app.request('GET', f'/api/overlay?step=camera&i={frame}&cam=0')[1] == camera
    finally:
        _stop(app)


def test_app_events_report_progress(app: App) -> None:
    """Checklist 7b: progress keeps arriving while a job runs."""
    app.request('POST', '/api/config', {'grid_confirmed': True})
    conn = http.client.HTTPConnection('127.0.0.1', app.port, timeout=60)
    conn.request('GET', f'/api/events?t={app.token}', headers={'Host': f'127.0.0.1:{app.port}'})
    stream = conn.getresponse()
    assert stream.status == 200
    assert app.request('POST', '/api/run', {'step': 'camera'})[0] == 200
    stages, jobs, messages, state = set(), set(), 0, {}
    deadline = time.monotonic() + RUN_WAIT_S
    while 'done' not in jobs and time.monotonic() < deadline:
        line = stream.readline().decode()
        if not line.startswith('data: '):
            continue
        state = json.loads(line[6:])
        messages += 1
        stages.add(state['progress']['stage'])
        jobs.add(state['progress']['job'])
    conn.close()
    # The synthetic run takes about a second and messages are throttled, so
    # not every stage is seen; the solver history shows the solve was followed.
    assert 'done' in jobs and 'running' in jobs, jobs
    assert stages & {'load', 'detect', 'init', 'solve'}, stages
    assert messages >= 2
    assert state['progress']['iteration'] > 0 and state['progress']['history'], state['progress']


def test_app_cancel_saves_nothing(app: App) -> None:
    """Checklist 5b: a cancelled run stops and leaves the result folder as it was."""
    app.request('POST', '/api/config', {'grid_confirmed': True})
    assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
    app.request('POST', '/api/cancel', {})
    state = app.wait_idle()
    assert state['progress']['job'] == 'cancelled', state['progress']
    assert state['progress']['camera_state'] == 'cancelled'
    result = Path(state['config']['result_path'])
    assert not (result / 'calibration.json').exists()
    assert not (result / 'runs').exists() or not any((result / 'runs').iterdir())
    # The same session can still run to the end afterwards.
    assert app.request('POST', '/api/run', {'step': 'camera'})[0] == 200
    assert app.wait_idle()['progress']['camera_state'] == 'saved'


def test_second_start_shows_the_running_app(app: App, tmp_path: Path) -> None:
    """Checklist 14a: starting again shows the app already running."""
    log = tmp_path / 'second.log'
    proc = _start_app(['--dataset-path', 'x', '--dataset-type', 'euroc', '--aprilgrid', 'x',
                       '--result-path', str(tmp_path / 'r2'), '--cam-types', 'pinhole'], log)
    assert proc.wait(timeout=60) == 0, log.read_text()[-2000:]
    assert f'already running: http://127.0.0.1:{app.port}/?t={app.token}' in log.read_text()


def test_browsing_returns_names_and_never_file_content(app: App, tmp_path: Path) -> None:
    """Checklist 9a: only names, sizes and kinds, and the fields of recordings and grids."""
    secret = tmp_path / 'notes'
    secret.mkdir()
    (secret / 'secret.json').write_text('{"password": "hunter2"}')
    (secret / 'aprilgrid_fake.json').write_text('{"password": "hunter2"}')
    os.symlink(secret / 'secret.json', secret / 'link.json')
    status, listing = app.request('GET', f'/api/browse?path={secret}')
    assert status == 200 and 'hunter2' not in json.dumps(listing)
    assert {e['name'] for e in listing['entries']} == {'secret.json', 'aprilgrid_fake.json', 'link.json'}
    for path in ('secret.json', 'aprilgrid_fake.json', 'link.json'):
        for api in ('grid', 'inspect'):
            status, reply = app.request('GET', f'/api/{api}?path={secret / path}')
            assert status == 400 and 'hunter2' not in json.dumps(reply), (api, path, reply)
    assert app.request('GET', f'/api/browse?path={secret}', token=False)[0] == 403


def test_result_folder_without_write_access_is_refused_before_a_run(app: App, tmp_path: Path) -> None:
    locked = tmp_path / 'locked'
    locked.mkdir()
    locked.chmod(0o500)
    try:
        status, reply = app.request('POST', '/api/result_folder', {'path': str(locked)})
        assert status == 400 and not reply['ok'], reply
        app.request('POST', '/api/config', {'grid_confirmed': True, 'result_path': str(locked)})
        status, reply = app.request('POST', '/api/run', {'step': 'all'})
        assert status == 400 and 'cannot write' in reply['error'], reply
        assert not app.request('GET', '/api/state')[1]['running']
    finally:
        locked.chmod(0o700)


def test_recording_without_imu_disables_the_imu_step(app: App) -> None:
    """Checklist 13a for the single-camera stills setup: no IMU, tab 2 off."""
    cfg = app.request('GET', '/api/state')[1]['config']
    status, info = app.request('GET', f"/api/inspect?path={cfg['dataset_path']}")
    assert status == 200 and info['has_imu'] is False and info['dataset_type'] == 'euroc'
    assert [t['usable'] for t in info['image_topics']] == [True]


def test_inspect_describes_each_kind_of_recording(tmp_path: Path, app: App, app_frames) -> None:
    """Checklists 9b and 13a: what Open recording is told about a bag folder, its .mcap file, a bag folder without
    metadata.yaml, a stereo photo set and a bag of compressed images."""
    rosbag2_py = pytest.importorskip('rosbag2_py')
    inspect = lambda path: app.request('GET', f'/api/inspect?path={path}')[1]  # noqa: E731
    bag = _write_bag(tmp_path / 'bag', app_frames[:3])
    folder = inspect(bag)
    assert folder['dataset_type'] == 'bag2' and folder['has_imu'] and folder['imu_count'] == 3, folder
    assert [(t['name'], t['usable'], t['count']) for t in folder['image_topics']] == [(BAG_TOPICS[0], True, 3), (BAG_TOPICS[1], True, 3)]
    file = inspect(next(bag.glob('*.mcap')))
    assert file['dataset_type'] == 'mcap' and file['image_topics'] == folder['image_topics'] and file['has_imu'], file
    (bag / 'metadata.yaml').unlink()
    bare = inspect(bag)
    assert bare.get('ok') is False or bare['image_topics'] == folder['image_topics'], bare
    (tmp_path / 'pair').mkdir()
    stereo = inspect(_stereo_dataset(tmp_path / 'pair', app_frames[:3]))
    assert stereo['dataset_type'] == 'euroc' and not stereo['has_imu'] and [t['usable'] for t in stereo['image_topics']] == [True, True]
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(tmp_path / 'packed'), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    writer.create_topic(rosbag2_py.TopicMetadata(id=0, name='/cam/compressed', type='sensor_msgs/msg/CompressedImage',
                                                 serialization_format='cdr'))
    del writer
    packed = inspect(tmp_path / 'packed')
    assert [(t['name'], t['usable']) for t in packed['image_topics']] == [('/cam/compressed', False)], packed


def test_bad_settings_are_refused(app: App) -> None:
    for body in ({'cam_types': ['fisheye']}, {'radtan8_terms': 5}, {'imu_noise': [0, 1, 1, 1]},
                 {'imu_noise': [1, 1, 1]}, {'reject_px': -1}, {'dataset_path': 3},
                 {'holdout_every': 1}, {'holdout_every': -2}, {'holdout_every': 2.5},
                 {'radtan8_terms': 8.0}, {'holdout_every': 1e20},
                 # Checklist 15j3: a ticked box needs a number the run can use.
                 {'reject_on': True}, {'holdout_on': True}, {'reject_on': True, 'reject_px': 0},
                 {'holdout_on': True, 'holdout_every': 0}, {'reject_on': 1}, {'holdout_on': 'yes'},
                 {'readmit_frames': 1},
                 # Below the smallest --reject-px. The last one scales to 0 on a small image, which the
                 # camera step asserts against.
                 {'reject_px': 1e-7}, {'reject_px': 1e-7, 'reject_on': False}, {'reject_px': 1001},
                 {'reject_px': 5e-324, 'reject_on': True}):
        status, reply = app.request('POST', '/api/config', body)
        assert status == 400 and not reply['ok'], (body, reply)
    status, reply = app.request('POST', '/api/config', 'not an object')
    assert status == 400
    assert app.request('POST', '/api/config', {'reject_px': 1e-6})[1]['ok']


def test_sidebar_options_reach_the_settings(app: App) -> None:
    """The step view's Options set the hold-out, which the page could not send before."""
    assert app.request('POST', '/api/config', {'holdout_every': 5, 'reject_px': 2.5})[1]['ok']
    cfg = app.request('GET', '/api/state')[1]['config']
    assert cfg['holdout_every'] == 5 and cfg['reject_px'] == 2.5
    # A number sent alone is "on", as before the tick boxes; 0 sent alone is "off".
    assert cfg['holdout_on'] is True and cfg['reject_on'] is True
    assert app.request('POST', '/api/config', {'reject_px': 0})[1]['ok']
    cfg = app.request('GET', '/api/state')[1]['config']
    assert cfg['reject_on'] is False and cfg['holdout_on'] is True
    assert app.request('POST', '/api/config', {'holdout_every': 0})[1]['ok']
    cfg = app.request('GET', '/api/state')[1]['config']
    assert cfg['holdout_on'] is False and cfg['reject_on'] is False
    # A request with neither key of an option leaves its box alone, off with a kept number or on.
    assert app.request('POST', '/api/config', {'reject_px': 3.0, 'reject_on': False, 'holdout_every': 5})[1]['ok']
    assert app.request('POST', '/api/config', {'save_yaml': True})[1]['ok']
    cfg = app.request('GET', '/api/state')[1]['config']
    assert (cfg['reject_px'], cfg['reject_on'], cfg['holdout_every'], cfg['holdout_on']) == (3.0, False, 5, True)
    # The box alone turns a kept number back on.
    assert app.request('POST', '/api/config', {'reject_on': True})[1]['ok']
    cfg = app.request('GET', '/api/state')[1]['config']
    assert (cfg['reject_px'], cfg['reject_on']) == (3.0, True)
    # Each box follows its own number: hold-out 0 sent alone turns hold-out off beside a reject number above 0.
    assert app.request('POST', '/api/config', {'holdout_every': 0})[1]['ok']
    cfg = app.request('GET', '/api/state')[1]['config']
    assert (cfg['holdout_on'], cfg['reject_on']) == (False, True)


def test_option_with_its_box_off_keeps_its_number_and_is_left_out_of_the_run(app: App) -> None:
    """Checklist 15j3: the tick box, not an empty field, turns "Drop corners above" and "Hold out" off."""
    result = Path(app.request('GET', '/api/state')[1]['config']['result_path'])
    numbers = {'holdout_every': 4, 'reject_px': 2.0}
    assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
    # One box on at a time, so a box wired to the other option's number is seen.
    for holdout_on, reject_on in ((True, False), (False, True), (False, False)):
        boxes = {**numbers, 'holdout_on': holdout_on, 'reject_on': reject_on}
        assert app.request('POST', '/api/config', boxes)[1]['ok']
        cfg = app.request('GET', '/api/state')[1]['config']
        assert {k: cfg[k] for k in boxes} == boxes
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        state = app.wait_idle()
        assert state['progress']['camera_state'] == 'saved', state['progress']
        status = json.loads((result / 'run_status.json').read_text())
        assert (status.get('holdout_every') == 4, 'holdout' in status) == (holdout_on, holdout_on), status
        assert ('reject' in status and status['reject']['px_at_800'] == 2.0, 'reject' in status) == (reject_on, reject_on), status
    # "Retry frames left out" reaches the run only while its box is ticked.
    assert 'frames_readmitted' not in status and cfg['readmit_frames'] is False, (status, cfg)
    assert app.request('POST', '/api/config', {'readmit_frames': True})[1]['ok']
    assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
    assert app.wait_idle()['progress']['camera_state'] == 'saved'
    assert json.loads((result / 'run_status.json').read_text())['frames_readmitted'] == 0
    assert app.request('POST', '/api/config', {'readmit_frames': False})[1]['ok']
    # A number typed while the box is off is kept and still not used.
    assert app.request('POST', '/api/config', {'reject_px': 3.0, 'reject_on': False})[1]['ok']
    cfg = app.request('GET', '/api/state')[1]['config']
    assert cfg['reject_px'] == 3.0 and cfg['reject_on'] is False


def test_lens_model_changed_between_two_runs_is_the_model_of_the_second_result(app: App) -> None:
    """Checklist 15j4: the "Lens model" list of Options changes the model and the step runs again in place."""
    result = Path(app.request('GET', '/api/state')[1]['config']['result_path'])
    assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
    # The second model is what the list sends: one entry for each camera of the settings.
    for model, terms in (('pinhole', 4), ('pinhole-radtan8', 13), ('kb4', 8)):
        assert app.request('POST', '/api/config', {'cam_types': [model]})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        state = app.wait_idle()
        assert state['progress']['camera_state'] == 'saved', (model, state['progress'])
        saved = json.loads((result / 'calibration.json').read_text())['value0']['intrinsics']
        # Not the result before under a new name: the model's own number of terms was solved.
        assert [(cam['camera_type'], len(cam['intrinsics'])) for cam in saved] == [(model, terms)], saved
        assert state['results']['camera']['grade']['pass'] is True, (model, state['results']['camera']['grade'])


def test_four_lens_terms_with_another_lens_model_are_refused_before_the_run(app: App) -> None:
    """Checklist 15j4: the pair the camera step cannot run is refused at RUN, in the page's words."""
    assert app.request('POST', '/api/config', {'grid_confirmed': True, 'cam_types': ['kb4'], 'radtan8_terms': 4})[1]['ok']
    status, reply = app.request('POST', '/api/run', {'step': 'all'})
    assert status != 200 and reply['error'] == 'Lens terms 4 needs the pinhole-radtan8 lens model for every camera', reply
    assert app.request('GET', '/api/state')[1]['running'] is False
    # Either way out is accepted: the model the terms belong to, or 8 terms.
    assert app.request('POST', '/api/config', {'cam_types': ['pinhole-radtan8']})[1]['ok']
    assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
    assert app.wait_idle()['progress']['camera_state'] == 'saved'
    assert app.request('POST', '/api/config', {'cam_types': ['kb4'], 'radtan8_terms': 8})[1]['ok']
    assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
    assert app.wait_idle()['progress']['camera_state'] == 'saved'


def test_options_given_on_the_command_line_start_with_their_boxes_on(tmp_path: Path, app_frames) -> None:
    """Checklist 15j3: --holdout-every and --reject-px each tick their own box; without them the boxes are off."""
    args = ['--dataset-path', str(_mono_dataset(tmp_path, [f[0] for f in app_frames])), '--dataset-type', 'euroc',
            '--aprilgrid', str(_aprilgrid(tmp_path)), '--result-path', str(tmp_path / 'result'), '--cam-types', 'pinhole']
    for n, (extra, want) in enumerate(((['--holdout-every', '4'], (4, True, 0.0, False, False)),
                                       (['--reject-px', '2.0'], (0, False, 2.0, True, False)),
                                       (['--readmit-frames'], (0, False, 0.0, False, True)),
                                       ([], (0, False, 0.0, False, False)))):
        log = tmp_path / f'app_{n}.log'
        proc = _start_app(args + extra, log)
        app = App(proc, *_address(proc, log), log)
        try:
            cfg = app.request('GET', '/api/state')[1]['config']
            assert (cfg['holdout_every'], cfg['holdout_on'], cfg['reject_px'], cfg['reject_on'],
                    cfg['readmit_frames']) == want, cfg
        finally:
            _stop(app)


def test_save_is_refused_without_an_unsaved_imu_result(app: App) -> None:
    """SAVE keeps only a camera-IMU result that finished without converging."""
    assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
    status, reply = app.request('POST', '/api/run', {'step': 'save'})
    assert status == 409 and 'no unsaved camera + IMU result' in reply['error'], reply
    assert app.request('GET', '/api/state')[1]['running'] is False


def test_typed_result_folder_is_not_made(app: App, tmp_path: Path) -> None:
    """A path typed into "Save to" made a folder on every typo; only New folder makes one."""
    typo = tmp_path / 'resutl'
    status, reply = app.request('POST', '/api/result_folder', {'path': str(typo), 'create': False})
    assert status == 400 and 'does not exist' in reply['error'], reply
    assert not typo.exists()
    assert app.request('POST', '/api/result_folder', {'path': str(typo), 'create': True})[1]['ok']
    assert typo.is_dir()


def test_state_has_the_ram_estimate_of_the_recording(app: App) -> None:
    """The RAM row of Open recording: the run's own estimate and the free memory."""
    ram = app.request('GET', '/api/state')[1]['ram']
    assert ram['known'] is True and ram['needed'] > 0 and ram['available'] > 0, ram


def test_shutdown_ends_the_app(app: App) -> None:
    assert app.request('POST', '/api/shutdown', {})[0] == 200
    assert app.proc.wait(timeout=30) == 0


def test_no_arguments_opens_the_app_on_open_recording(tmp_path: Path) -> None:
    """Checklist 14a: the desktop icon starts the program with no arguments."""
    log = tmp_path / 'empty.log'
    proc = _start_app([], log)
    try:
        port, token = _address(proc, log)
        app = App(proc, port, token, log)
        status, state = app.request('GET', '/api/state')
        assert status == 200 and state['config']['dataset_path'] == '', state['config']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 400
    finally:
        proc.terminate()
        proc.wait(timeout=30)


@pytest.mark.parametrize('args', [['--dataset-path', '/x'], ['--no-gui'], ['--gui-quit', '--gui-press', 'run_all']])
def test_some_but_not_all_run_options_is_an_error(tmp_path: Path, args: list[str]) -> None:
    """Only the app may start empty; a partial command line names what is missing."""
    log = tmp_path / 'partial.log'
    proc = _start_app(args, log)
    assert proc.wait(timeout=60) == 1, log.read_text()[-2000:]
    assert 'ERROR: missing' in log.read_text()


def _status_folder(folder: Path, camera: dict | None, imu: dict | None) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    if camera is not None:
        (folder / 'run_status.json').write_text(json.dumps(camera))
    if imu is not None:
        (folder / 'run_status_imu.json').write_text(json.dumps(imu))
    return folder


def _app_on(tmp_path: Path, result: Path, extra: list | None = None, **kw) -> App:
    log = tmp_path / f'app_{len(list(tmp_path.iterdir()))}.log'
    args = ['--dataset-path', '/nonexistent', '--dataset-type', 'euroc', '--aprilgrid', '/nonexistent',
            '--result-path', result, '--cam-types', 'pinhole', *(extra or [])]
    proc = _start_app(args, log, **kw)
    port, token = _address(proc, log)
    return App(proc, port, token, log)


def _stop(app: App) -> None:
    if app.proc.poll() is None:
        app.proc.terminate()
        app.proc.wait(timeout=30)


def test_status_file_with_null_numbers_does_not_stop_the_app(tmp_path: Path) -> None:
    """A run with no usable corners writes "mean_px": null; value() threw on it at start."""
    result = _status_folder(tmp_path / 'r', {'exit_code': 1, 'converged': False,
                                             'train': {'mean_px': None, 'rms_px': None}},
                            {'converged': None, 'mean_px': None, 'gravity_m_s2': None})
    app = _app_on(tmp_path, str(result))
    try:
        status, state = app.request('GET', '/api/state')
        assert status == 200
        assert state['results']['camera']['grade']['pass'] is False
        assert state['results']['imu']['grade']['pass'] is False
    finally:
        _stop(app)


@pytest.mark.parametrize('camera_mean,imu_mean,gravity,grades', [
    (0.9, 0.5, 9.81, ('pass', 'pass', 'pass')),
    (1.1, 1.5, 9.70, ('fail', 'amber', 'pass')),
    (0.4, 2.5, 9.50, ('pass', 'fail', 'fail')),
])
def test_results_are_graded_against_the_limits(tmp_path: Path, camera_mean, imu_mean, gravity, grades) -> None:
    """Checklist 12b: camera mean under 1 px; IMU mean under 2 px, caution from 1 px; gravity 9.81 +- 0.15."""
    result = _status_folder(tmp_path / 'r', {'exit_code': 0, 'converged': True,
                                             'train': {'mean_px': camera_mean, 'rms_px': 0.5}},
                            {'converged': True, 'mean_px': imu_mean, 'gravity_m_s2': gravity})
    app = _app_on(tmp_path, str(result))
    try:
        res = app.request('GET', '/api/state')[1]['results']
        cam = {r['name']: r['grade'] for r in res['camera']['grade']['rows']}
        imu = {r['name']: r['grade'] for r in res['imu']['grade']['rows']}
        assert (cam['Mean error'], imu['Mean error'], imu['Gravity']) == grades
    finally:
        _stop(app)


_SETTLE = 'the rejected corners did not settle in 6 refit(s)'


@pytest.mark.parametrize('extra,grades,notes,missed', [
    ({}, {}, {}, []),
    ({'reject': {'px_at_800': 1, 'refits': 2, 'stable': True, 'corners_rejected': 40, 'frames_dropped': 1},
      'holdout_every': 5, 'holdout_converged': True, 'holdout': {'mean_px': 0.6}},
     {'Rejected corners': ('pass', 40), 'Held-out error': ('info', 0.6)},
     {'Rejected corners': '1 frame(s) dropped, settled after 2 refit(s)'}, []),
    ({'exit_code': 2, 'reject': {'px_at_800': 1, 'refits': 6, 'stable': False, 'corners_rejected': 90,
                                 'frames_dropped': 0},
      'holdout_every': 5, 'holdout_converged': False, 'holdout': {'mean_px': 0.7}},
     {'Rejected corners': ('fail', 90), 'Held-out error': ('amber', 0.7)},
     {'Rejected corners': '0 frame(s) dropped, not settled after 6 refit(s)',
      'Held-out error': 'the held-out fit did not converge'}, [_SETTLE]),
    ({'exit_code': 2, 'converged': False, 'train': {'mean_px': 1.2, 'rms_px': 0.5}}, {}, {},
     ['the mean error is not under 1 px', 'the solve did not converge']),
    ({'train': {'mean_px': None}}, {}, {}, ['the result has no mean error']),
    ({'reject': {'stable': None}}, {'Rejected corners': ('fail', None)},
     {'Rejected corners': '0 frame(s) dropped, not settled after 0 refit(s)'},
     ['the rejected corners did not settle in 0 refit(s)']),
    ({'reject': {'stable': True, 'refits': -3, 'frames_dropped': 1e20, 'corners_rejected': 5}},
     {'Rejected corners': ('pass', 5)}, {'Rejected corners': '0 frame(s) dropped, settled after 0 refit(s)'}, []),
    ({'reject': 3, 'holdout': [1]}, {}, {}, []),
    ({'frames_used': [3, 8], 'frames_usable': [4, 8]}, {'Frames used': ('info', 75.0)}, {}, []),
    ({'holdout_every': 5, 'holdout_converged': True, 'holdout_frames': 30, 'holdout_frames_fitted': 16,
      'holdout': {'mean_px': 0.5}}, {'Held-out error': ('info', 0.5)},
     {'Held-out error': 'from 16 of 30 held-out frame(s)'}, []),
    ({'holdout_every': 5, 'holdout_converged': True, 'holdout_frames': 30, 'holdout_frames_fitted': 30,
      'holdout': {'mean_px': 0.5}}, {'Held-out error': ('info', 0.5)}, {}, []),
    ({'frames_used': [8], 'frames_usable': [8]}, {'Frames used': ('info', 100.0)}, {}, []),
    ({'frames_used': [8], 'frames_usable': [8], 'frames_readmitted': 3}, {'Frames used': ('info', 100.0)},
     {'Frames used': '3 frame(s) added on the retry'}, []),
    ({'frames_used': [3], 'frames_usable': [2]}, {}, {}, []),
    ({'frames_used': [3, 1], 'frames_usable': [4]}, {}, {}, []),
    ({'frames_used': [-1], 'frames_usable': [4]}, {}, {}, []),
    ({'frames_used': 'x', 'frames_usable': [0]}, {}, {}, []),
    ({'frames_used': [0], 'frames_usable': [0]}, {}, {}, []),
])
def test_results_say_which_limit_was_missed(tmp_path: Path, extra, grades, notes, missed) -> None:
    """Checklist 15j: a rejected set that did not settle saved with exit 2 while every results row read PASS."""
    status = {'exit_code': 0, 'converged': True, 'train': {'mean_px': 0.4, 'rms_px': 0.5}, **extra}
    app = _app_on(tmp_path, str(_status_folder(tmp_path / 'r', status, None)))
    try:
        grade = app.request('GET', '/api/state')[1]['results']['camera']['grade']
        rows = {r['name']: r for r in grade['rows']}
        assert [r['name'] for r in grade['rows']] == ['Mean error', 'RMS error', *grades, 'Converged']
        assert {n: (rows[n]['grade'], rows[n]['value']) for n in grades} == grades
        assert {n: r['note'] for n, r in rows.items() if 'note' in r} == notes
        assert grade['missed'] == missed and grade['pass'] is (not missed)
    finally:
        _stop(app)


def test_imu_results_say_which_limit_was_missed(tmp_path: Path) -> None:
    result = _status_folder(tmp_path / 'r', None, {'converged': False, 'mean_px': 2.5, 'gravity_m_s2': 9.5})
    app = _app_on(tmp_path, str(result))
    try:
        grade = app.request('GET', '/api/state')[1]['results']['imu']['grade']
        assert grade['missed'] == ['the mean error is not under 2 px', 'gravity is not within 0.15 m/s2 of 9.81',
                                   'the solve did not converge']
    finally:
        _stop(app)


def test_stills_run_that_misses_a_limit_says_which_and_names_no_imu_step(app: App) -> None:
    """Checklist 15j: the banner read "RUN ALL stopped before the IMU step" for stills, and named no limit."""
    assert app.request('POST', '/api/config', {'grid_confirmed': True, 'reject_px': REJECT_UNSETTLED})[1]['ok']
    assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
    state = app.wait_idle()
    progress, result = state['progress'], state['results']['camera']
    assert progress['camera_state'] == 'saved_missed_limit' and progress['exit_code'] == 2, progress
    assert result['status']['reject']['stable'] is False
    refits = result['status']['reject']['refits']
    reason = f'the rejected corners did not settle in {refits} refit(s)'
    assert result['grade']['missed'] == [reason]
    rejected = next(r for r in result['grade']['rows'] if r['name'] == 'Rejected corners')
    assert (rejected['grade'], rejected['value']) == ('fail', result['status']['reject']['corners_rejected'])
    assert progress['has_imu'] is False and progress['imu_step_skipped'] is False
    assert progress['stopped_reason'] == 'the camera step did not pass: ' + reason


def test_run_all_that_stops_before_the_imu_step_says_so(tmp_path: Path, late_bag: Path) -> None:
    """Checklist 15j: only a RUN ALL that had an IMU step to go on to reports that it stopped before it."""
    log = tmp_path / 'app.log'
    proc = _start_app(['--dataset-path', str(late_bag), '--dataset-type', 'bag2', '--aprilgrid',
                       str(_aprilgrid(tmp_path)), '--result-path', str(tmp_path / 'result'), '--cam-types', 'pinhole',
                       '--gyro-noise-std', '0.0005', '--accel-noise-std', '0.02'], log)
    app = App(proc, *_address(proc, log), log)
    try:
        assert app.request('POST', '/api/config', {'grid_confirmed': True, 'reject_px': REJECT_UNSETTLED})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        progress = app.wait_idle()['progress']
        assert progress['camera_state'] == 'saved_missed_limit' and progress['imu_state'] == 'not_run', progress
        assert progress['has_imu'] is True and progress['imu_step_skipped'] is True
        assert 'did not settle' in progress['stopped_reason']
        # The camera step alone, or with "Continue to the IMU step" off, skips nothing.
        assert app.request('POST', '/api/run', {'step': 'camera'})[0] == 200
        progress = app.wait_idle()['progress']
        assert progress['camera_state'] == 'saved_missed_limit', progress
        assert progress['has_imu'] is True and progress['imu_step_skipped'] is False
        assert app.request('POST', '/api/config', {'continue_to_imu': False})[1]['ok']
        assert app.request('POST', '/api/run', {'step': 'all'})[0] == 200
        progress = app.wait_idle()['progress']
        assert progress['camera_state'] == 'saved_missed_limit' and progress['imu_step_skipped'] is False, progress
    finally:
        _stop(app)


def test_bytes_that_are_not_utf8_do_not_stop_the_app(tmp_path: Path) -> None:
    """json dump() threw on such bytes, which ended the program from the event stream."""
    result = os.fsencode(str(tmp_path)) + b'/r\xff'
    app = _app_on(tmp_path, result)
    try:
        assert app.request('GET', '/api/state')[0] == 200
        conn = http.client.HTTPConnection('127.0.0.1', app.port, timeout=30)
        conn.request('GET', f'/api/events?t={app.token}', headers={'Host': f'127.0.0.1:{app.port}'})
        line = b''
        stream = conn.getresponse()
        while not line.startswith(b'data: '):
            line = stream.readline()
        conn.close()
        assert app.proc.poll() is None
    finally:
        _stop(app)


def test_zero_imu_noise_is_refused(tmp_path: Path) -> None:
    log = tmp_path / 'noise.log'
    proc = _start_app(['--dataset-path', '/x', '--dataset-type', 'euroc', '--aprilgrid', '/x',
                       '--result-path', str(tmp_path / 'r'), '--cam-types', 'pinhole', '--accel-noise-std', '0'], log)
    assert proc.wait(timeout=60) == 1
    assert 'finite and above 0' in log.read_text()


def test_relative_result_path_is_made_absolute(tmp_path: Path) -> None:
    app = _app_on(tmp_path, 'relative_result', cwd=tmp_path)
    try:
        cfg = app.request('GET', '/api/state')[1]['config']
        assert cfg['result_path'] == str(tmp_path / 'relative_result') + '/', cfg
    finally:
        _stop(app)


def test_another_grid_must_be_confirmed_again(app: App, tmp_path: Path) -> None:
    """The wrong grid scales the baseline with no error; the server, not only the page, clears the tick."""
    assert app.request('POST', '/api/config', {'grid_confirmed': True})[1]['ok']
    other = tmp_path / 'aprilgrid_other.json'
    other.write_text(json.dumps({'tagCols': 6, 'tagRows': 6, 'tagSize': 0.04, 'tagSpacing': 0.3}))
    assert app.request('POST', '/api/config', {'aprilgrid_path': str(other)})[1]['ok']
    assert app.request('GET', '/api/state')[1]['config']['grid_confirmed'] is False
    assert app.request('POST', '/api/config', {'aprilgrid_path': 'relative.json'})[0] == 400
    # Not even in the request that sets it.
    third = tmp_path / 'aprilgrid_third.json'
    third.write_text(other.read_text())
    assert app.request('POST', '/api/config', {'aprilgrid_path': str(third), 'grid_confirmed': True})[1]['ok']
    assert app.request('GET', '/api/state')[1]['config']['grid_confirmed'] is False


def test_unknown_dataset_type_is_refused(app: App) -> None:
    """The reader factory aborts on an unknown type, which ended the app."""
    status, reply = app.request('POST', '/api/config', {'dataset_type': 'bag'})
    assert status == 400 and not reply['ok']
    assert app.request('POST', '/api/result_folder', {'path': 'relative'})[0] == 400


def test_grid_error_never_quotes_the_file(app: App, tmp_path: Path) -> None:
    """The JSON parser's message quoted what it read, which returned part of any file."""
    secret = tmp_path / 'aprilgrid_notes.json'
    secret.write_text('"hunter2 is the password\nmore')
    status, reply = app.request('GET', f'/api/grid?path={secret}')
    assert status == 400 and 'hunter2' not in json.dumps(reply), reply


def test_imu_program_opens_the_app_on_tab_2(tmp_path: Path, app_frames) -> None:
    """basalt_calibrate_imu with the guide's arguments opens the app on the camera + IMU tab."""
    grid = _aprilgrid(tmp_path)
    dataset = _mono_dataset(tmp_path, [f[0] for f in app_frames])
    log = tmp_path / 'imu.log'
    proc = _start_app(['--dataset-path', str(dataset), '--dataset-type', 'euroc', '--aprilgrid', str(grid),
                       '--result-path', str(tmp_path / 'r'), '--gyro-noise-std', '0.0005', '--accel-noise-std',
                       '0.02', '--opt-cam-time-offset'], log, binary=IMU_BINARY)
    try:
        port, token = _address(proc, log)
        app = App(proc, port, token, log)
        cfg = app.request('GET', '/api/state')[1]['config']
        assert cfg['start_tab'] == 2 and cfg['dataset_path'] == str(dataset) and cfg['imu_noise'][:2] == [0.02, 0.0005]
        app.request('POST', '/api/config', {'grid_confirmed': True})
        assert app.request('POST', '/api/run', {'step': 'imu'})[0] == 200
        state = app.wait_idle()
        # No camera result and no IMU data here: the step starts and fails cleanly.
        assert state['progress']['imu_state'] == 'failed', state['progress']
    finally:
        proc.terminate()
        proc.wait(timeout=30)


def test_the_page_opens_in_chrome_with_its_token(tmp_path: Path) -> None:
    """The browser is started without a shell, with the page address as one argument."""
    bin_dir = tmp_path / 'bin'
    bin_dir.mkdir()
    record = tmp_path / 'chrome_args'
    stub = bin_dir / 'google-chrome'
    stub.write_text(f'#!/bin/sh\nprintf "%s\\n" "$@" > {record}\n')
    stub.chmod(0o755)
    app = _app_on(tmp_path, str(tmp_path / 'r'), browser=True,
                  env_extra={'PATH': f"{bin_dir}:{os.environ['PATH']}"})
    try:
        deadline = time.monotonic() + 10
        while not record.exists() and time.monotonic() < deadline:
            time.sleep(0.1)
        assert record.read_text().splitlines() == [f'--app=http://127.0.0.1:{app.port}/?t={app.token}']
    finally:
        _stop(app)
