#!/usr/bin/env python3
"""Convert a folder of still images into a single-camera EuRoC dataset.

The output is what ``basalt_calibrate --dataset-type euroc`` reads::

    <out>/mav0/cam0/data/<timestamp_ns>.png   8-bit grey
    <out>/mav0/cam0/data.csv                  timestamp_ns,filename
    <out>/manifest.csv                        timestamp_ns,filename,source
    <out>/dataset_info.json                   downscale and image sizes

Stills have no shared clock, so timestamps are synthetic: monotonic, 100 ms
apart, in source filename order. ``manifest.csv`` maps each timestamp back to
its source file so bad frames can be dropped by name.

Pixels are kept in stored sensor order. EXIF orientation is ignored on
purpose: intrinsics are only valid in the frame the sensor wrote.

Run from src/basalt_ros2:
    python3 scripts/stills_to_euroc.py --input <stills dir> --output <dataset dir> [--downscale N]
"""

from __future__ import annotations

import argparse
import csv
import json
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np
import numpy.typing as npt

IMAGE_SUFFIXES = ('.jpg', '.jpeg', '.png', '.tif', '.tiff')
FIRST_TIMESTAMP_NS = 1_000_000_000
TIMESTAMP_STEP_NS = 100_000_000
MAX_IMAGES = 100_000

GreyImage = npt.NDArray[np.uint8]


def list_stills(input_dir: Path) -> list[Path]:
    """Return the image files in a folder, sorted by name.

    Parameters
    ----------
    input_dir : Path
        Folder holding the stills.

    Returns
    -------
    list[Path]
        Sorted image paths.

    Raises
    ------
    ValueError
        The folder does not exist, holds no images, or holds more than MAX_IMAGES.
    """
    if not input_dir.is_dir():
        raise ValueError(f'{input_dir} is not a folder')
    paths = sorted(p for p in input_dir.iterdir()
                   if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES)
    if not paths:
        raise ValueError(f'no images in {input_dir}')
    if len(paths) > MAX_IMAGES:
        raise ValueError(f'{len(paths)} images exceeds the limit of {MAX_IMAGES}')
    return paths


def load_grey(path: Path) -> GreyImage:
    """Load an image as 8-bit grey in stored pixel order.

    Parameters
    ----------
    path : Path
        Image file.

    Returns
    -------
    GreyImage
        2-D uint8 array, rows x cols as stored in the file.

    Raises
    ------
    ValueError
        The file cannot be decoded.
    """
    # WHY: cv2.imread applies EXIF orientation by default, which would turn
    # some GoPro stills (Orientation 6) by 90 degrees and swap cx and cy.
    flags = cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION
    img: GreyImage | None = cv2.imread(str(path), flags)
    if img is None:
        raise ValueError(f'cannot decode {path}')
    assert img.ndim == 2 and img.dtype == np.uint8
    return img


def downscale(img: GreyImage, factor: int) -> GreyImage:
    """Shrink an image by an integer factor with area averaging.

    Parameters
    ----------
    img : GreyImage
        2-D image.
    factor : int
        Integer factor >= 1 that divides both dimensions.

    Returns
    -------
    GreyImage
        The shrunk image, or img itself when factor is 1.
    """
    assert factor >= 1
    if factor == 1:
        return img
    rows, cols = img.shape
    assert rows % factor == 0 and cols % factor == 0
    out: GreyImage = cv2.resize(img, (cols // factor, rows // factor), interpolation=cv2.INTER_AREA)
    return out


def _write_dataset(paths: list[Path], output_dir: Path, factor: int) -> int:
    """Write images, data.csv, manifest.csv and dataset_info.json; return the frame count."""
    cam_dir = output_dir / 'mav0' / 'cam0'
    data_dir = cam_dir / 'data'
    data_dir.mkdir(parents=True)

    source_size: tuple[int, int] | None = None
    rows_out: list[tuple[int, str, str]] = []
    for i, path in enumerate(paths):
        img = load_grey(path)
        size = (img.shape[1], img.shape[0])
        if source_size is None:
            source_size = size
            if size[0] % factor or size[1] % factor:
                raise ValueError(f'--downscale {factor} does not divide {size[0]} x {size[1]}')
        elif size != source_size:
            raise ValueError(f'{path.name} is {size[0]} x {size[1]}, '
                             f'expected {source_size[0]} x {source_size[1]}')
        t_ns = FIRST_TIMESTAMP_NS + i * TIMESTAMP_STEP_NS
        name = f'{t_ns}.png'
        if not cv2.imwrite(str(data_dir / name), downscale(img, factor)):
            raise ValueError(f'cannot write {data_dir / name}')
        rows_out.append((t_ns, name, path.name))

    assert source_size is not None and len(rows_out) == len(paths)
    with open(cam_dir / 'data.csv', 'w', newline='', encoding='utf-8') as f:
        f.write('#timestamp [ns],filename\n')
        for t_ns, name, _ in rows_out:
            f.write(f'{t_ns},{name}\n')
    with open(output_dir / 'manifest.csv', 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(['timestamp_ns', 'filename', 'source'])
        writer.writerows(rows_out)
    info = {
        'downscale': factor,
        'source_size': list(source_size),
        'size': [source_size[0] // factor, source_size[1] // factor],
        'num_frames': len(rows_out),
        'source_dir': str(paths[0].parent.resolve()),
    }
    (output_dir / 'dataset_info.json').write_text(json.dumps(info, indent=2) + '\n', encoding='utf-8')
    return len(rows_out)


def convert(input_dir: Path, output_dir: Path, factor: int) -> int:
    """Write the EuRoC dataset and return the number of frames.

    Parameters
    ----------
    input_dir : Path
        Folder of stills.
    output_dir : Path
        Dataset root to create; must not already hold mav0/.
    factor : int
        Integer downscale factor >= 1.

    Returns
    -------
    int
        Number of frames written.

    Raises
    ------
    ValueError
        Bad factor, missing input, mixed image sizes, a factor that does not
        divide the size, an undecodable image, or an existing dataset. A
        partly written mav0/ is removed again.
    """
    if factor < 1:
        raise ValueError(f'--downscale must be >= 1, got {factor}')
    if (output_dir / 'mav0').exists():
        raise ValueError(f'{output_dir}/mav0 already exists; use a fresh output folder')
    paths = list_stills(input_dir)
    try:
        return _write_dataset(paths, output_dir, factor)
    except (ValueError, OSError):
        # WHY: a half-written mav0/ made every rerun refuse the folder.
        shutil.rmtree(output_dir / 'mav0', ignore_errors=True)
        for name in ('manifest.csv', 'dataset_info.json'):
            (output_dir / name).unlink(missing_ok=True)
        raise


def main(argv: list[str] | None = None) -> int:
    """Command-line entry point; returns the process exit code."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', maxsplit=1)[0])
    parser.add_argument('--input', type=Path, required=True, help='Folder of stills.')
    parser.add_argument('--output', type=Path, required=True, help='Dataset folder to create.')
    parser.add_argument('--downscale', type=int, default=1,
                        help='Integer factor that divides both image dimensions (default 1).')
    args = parser.parse_args(argv)
    try:
        n = convert(args.input, args.output, args.downscale)
    except (ValueError, OSError) as e:
        print(f'ERROR: {e}', file=sys.stderr)
        return 1
    print(f'Wrote {n} frames to {args.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
