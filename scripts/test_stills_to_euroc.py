"""Tests for stills_to_euroc.py.

Run from src/basalt_ros2: python3 -m pytest scripts/test_stills_to_euroc.py
"""

import csv
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stills_to_euroc as s2e  # noqa: E402

WIDTH, HEIGHT = 48, 36


def _write_jpeg(path: Path, orientation: int | None = None, size=(WIDTH, HEIGHT)) -> None:
    """Write a colour JPEG with a distinct left-right gradient, optionally EXIF-rotated."""
    w, h = size
    rgb = np.zeros((h, w, 3), np.uint8)
    rgb[:, :, 1] = np.linspace(0, 255, w, dtype=np.uint8)[None, :]
    img = Image.fromarray(rgb)
    exif = Image.Exif()
    if orientation is not None:
        exif[274] = orientation
    img.save(path, quality=95, exif=exif)


def _stills(tmp_path: Path, n: int = 3, orientation: int | None = None) -> Path:
    d = tmp_path / 'stills'
    d.mkdir()
    for i in range(n):
        _write_jpeg(d / f'G{i:07d}.JPG', orientation)
    return d


def test_writes_grey_png_in_stored_orientation(tmp_path):
    # Orientation 6 means "rotate 90 degrees to display". The calibration must
    # see the stored pixels, so the PNG keeps the stored width x height.
    stills = _stills(tmp_path, n=1, orientation=6)
    out = tmp_path / 'ds'
    assert s2e.convert(stills, out, 1) == 1
    png = next((out / 'mav0' / 'cam0' / 'data').iterdir())
    img = cv2.imread(str(png), cv2.IMREAD_UNCHANGED)
    assert img.dtype == np.uint8 and img.ndim == 2
    assert img.shape == (HEIGHT, WIDTH)
    # The gradient still runs left to right, so no flip or rotation either.
    assert img[:, -4:].mean() > img[:, :4].mean() + 50


def test_timestamps_monotonic_and_manifest_maps_sources(tmp_path):
    stills = _stills(tmp_path, n=4)
    out = tmp_path / 'ds'
    s2e.convert(stills, out, 1)
    with open(out / 'mav0' / 'cam0' / 'data.csv') as f:
        rows = [r for r in csv.reader(f) if not r[0].startswith('#')]
    stamps = [int(r[0]) for r in rows]
    assert stamps == sorted(stamps) and len(set(stamps)) == 4
    for t_ns, name in rows:
        assert (out / 'mav0' / 'cam0' / 'data' / name).is_file()
        assert name == f'{t_ns}.png'
    with open(out / 'manifest.csv') as f:
        manifest = list(csv.DictReader(f))
    assert [m['source'] for m in manifest] == [f'G{i:07d}.JPG' for i in range(4)]
    assert [int(m['timestamp_ns']) for m in manifest] == stamps


def test_downscale_recorded_and_applied(tmp_path):
    stills = _stills(tmp_path, n=2)
    out = tmp_path / 'ds'
    s2e.convert(stills, out, 3)
    info = json.loads((out / 'dataset_info.json').read_text())
    assert info['downscale'] == 3
    assert info['source_size'] == [WIDTH, HEIGHT]
    assert info['size'] == [WIDTH // 3, HEIGHT // 3]
    png = next((out / 'mav0' / 'cam0' / 'data').iterdir())
    assert cv2.imread(str(png), cv2.IMREAD_UNCHANGED).shape == (HEIGHT // 3, WIDTH // 3)


def test_refuses_factor_that_does_not_divide(tmp_path):
    stills = _stills(tmp_path, n=1)
    with pytest.raises(ValueError, match='does not divide'):
        s2e.convert(stills, tmp_path / 'ds', 5)


def test_refuses_mixed_sizes(tmp_path):
    stills = _stills(tmp_path, n=1)
    _write_jpeg(stills / 'Z.JPG', size=(WIDTH, HEIGHT + 12))
    with pytest.raises(ValueError, match='expected'):
        s2e.convert(stills, tmp_path / 'ds', 1)


def test_refuses_existing_dataset(tmp_path):
    stills = _stills(tmp_path, n=1)
    out = tmp_path / 'ds'
    s2e.convert(stills, out, 1)
    with pytest.raises(ValueError, match='already exists'):
        s2e.convert(stills, out, 1)


def test_cli_exit_codes(tmp_path):
    stills = _stills(tmp_path, n=1)
    assert s2e.main(['--input', str(stills), '--output', str(tmp_path / 'a')]) == 0
    assert s2e.main(['--input', str(stills), '--output', str(tmp_path / 'b'), '--downscale', '0']) == 1


def test_missing_input_folder_exits_1(tmp_path):
    assert s2e.main(['--input', str(tmp_path / 'nope'), '--output', str(tmp_path / 'ds')]) == 1


def test_empty_folder_and_non_images_refused(tmp_path):
    d = tmp_path / 'stills'
    d.mkdir()
    (d / 'notes.txt').write_text('x')
    with pytest.raises(ValueError, match='no images'):
        s2e.convert(d, tmp_path / 'ds', 1)


def test_undecodable_image_leaves_no_partial_dataset(tmp_path):
    stills = _stills(tmp_path, n=2)
    (stills / 'Z_broken.JPG').write_bytes(b'not a jpeg')
    out = tmp_path / 'ds'
    with pytest.raises(ValueError, match='cannot decode'):
        s2e.convert(stills, out, 1)
    assert not (out / 'mav0').exists()
    # The rerun after removing the bad file must not be refused.
    (stills / 'Z_broken.JPG').unlink()
    assert s2e.convert(stills, out, 1) == 2
