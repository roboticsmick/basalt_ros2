#!/usr/bin/env python3
"""Export a single-camera basalt_calibrate result at the source image resolution.

Reads a ``basalt_calibrate --no-gui`` result folder (calibration.json,
per_image_reprojection.csv, run_status.json) and the stills_to_euroc.py
dataset it was run on (dataset_info.json, manifest.csv). Writes to the output
folder:

    calibration.json             Basalt format, scaled to the source resolution
    intrinsics.json              fx, fy, cx, cy, model, coefficients, size, errors
    per_image_reprojection.csv   source filename, corners, used, mean_px, max_px

A dataset downscaled by s is scaled back with fx = s * fx' and
cx = s * (cx' + 0.5) - 0.5 (pixel centres at integers). Distortion
coefficients act on normalised coordinates and are unchanged. Errors are
reported in source pixels. Only a converged run made from --dataset exports.

Run from src/basalt_ros2:
    python3 scripts/export_mono_intrinsics.py --result <result dir> --dataset <dataset dir> --output <dir>
"""

from __future__ import annotations

import argparse
import copy
import csv
import json
import math
import sys
from pathlib import Path
from typing import Any, TypedDict

PROJECTION_KEYS = ('fx', 'fy', 'cx', 'cy')


class ReportRow(TypedDict):
    """One row of the exported per-image list."""

    source: str
    timestamp_ns: int
    num_corners: int
    num_projected: int
    used: int
    mean_px: float
    max_px: float


def _read_json(path: Path) -> dict[str, Any]:
    data = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError(f'{path} is not a JSON object')
    return data


def scale_intrinsics(intr: dict[str, float], factor: int) -> dict[str, float]:
    """Scale Basalt intrinsics from a downscaled image back to source pixels.

    Parameters
    ----------
    intr : dict[str, float]
        Basalt ``intrinsics`` dict with fx, fy, cx, cy and distortion terms.
    factor : int
        Integer downscale factor >= 1 the dataset was made with.

    Returns
    -------
    dict[str, float]
        A new dict; distortion terms are copied unchanged.
    """
    assert factor >= 1
    out = dict(intr)
    out['fx'] = intr['fx'] * factor
    out['fy'] = intr['fy'] * factor
    out['cx'] = (intr['cx'] + 0.5) * factor - 0.5
    out['cy'] = (intr['cy'] + 0.5) * factor - 0.5
    return out


def check_run(result_dir: Path, dataset_dir: Path) -> None:
    """Refuse a result that failed, did not converge, or came from another dataset.

    Raises
    ------
    ValueError
        run_status.json is missing, not exit 0, or names another dataset.
    """
    status_path = result_dir / 'run_status.json'
    if not status_path.is_file():
        raise ValueError(f'{status_path} is missing; rerun basalt_calibrate --no-gui')
    status = _read_json(status_path)
    if status.get('exit_code') != 0:
        raise ValueError(f"{result_dir} did not converge (exit {status.get('exit_code')})")
    if Path(str(status.get('dataset_path', ''))).resolve() != dataset_dir.resolve():
        raise ValueError(f"{result_dir} was made from {status.get('dataset_path')}, not {dataset_dir}")


def read_report(result_dir: Path, dataset_dir: Path, factor: int) -> list[ReportRow]:
    """Join per_image_reprojection.csv with the manifest, errors in source pixels.

    Raises
    ------
    ValueError
        A report timestamp is missing from the manifest.
    """
    with open(dataset_dir / 'manifest.csv', encoding='utf-8') as f:
        source = {int(r['timestamp_ns']): r['source'] for r in csv.DictReader(f)}
    rows: list[ReportRow] = []
    with open(result_dir / 'per_image_reprojection.csv', encoding='utf-8') as f:
        for r in csv.DictReader(f):
            t_ns = int(r['timestamp_ns'])
            if t_ns not in source:
                raise ValueError(f'timestamp {t_ns} is not in {dataset_dir}/manifest.csv')
            rows.append(ReportRow(
                source=source[t_ns], timestamp_ns=t_ns,
                num_corners=int(r['num_corners']), num_projected=int(r['num_projected']),
                used=int(r['used']),
                mean_px=float(r['mean_px']) * factor, max_px=float(r['max_px']) * factor))
    return rows


def _scored(rows: list[ReportRow]) -> list[ReportRow]:
    return [r for r in rows if r['used'] and r['num_projected'] > 0 and math.isfinite(r['mean_px'])]


def summarise(rows: list[ReportRow]) -> dict[str, Any]:
    """Mean weighted by scored corners and overall max, over the frames the optimiser used.

    Raises
    ------
    ValueError
        No frame was used by the optimiser.
    """
    used = _scored(rows)
    if not used:
        raise ValueError('no frame was used by the optimiser')
    corners = sum(r['num_projected'] for r in used)
    mean = sum(r['mean_px'] * r['num_projected'] for r in used) / corners
    worst = max(used, key=lambda r: r['mean_px'])
    return {
        'mean_reprojection_px': mean,
        'max_reprojection_px': max(r['max_px'] for r in used),
        'frames_used': len(used),
        'frames_detected': len(rows),
        'corners_used': corners,
        'worst_frame': worst['source'],
        'worst_frame_mean_px': worst['mean_px'],
    }


def export(result_dir: Path, dataset_dir: Path, output_dir: Path) -> dict[str, Any]:
    """Write the three output files and return the intrinsics summary.

    Raises
    ------
    ValueError
        The run failed or came from another dataset, the calibration does not
        hold exactly one finite camera, or output_dir is an input folder.
    """
    out = output_dir.resolve()
    if out in (result_dir.resolve(), dataset_dir.resolve()):
        raise ValueError(f'--output {output_dir} must not be the result or dataset folder')
    check_run(result_dir, dataset_dir)

    info = _read_json(dataset_dir / 'dataset_info.json')
    factor = int(info['downscale'])
    calib = _read_json(result_dir / 'calibration.json')
    value = calib['value0']
    if len(value['intrinsics']) != 1:
        raise ValueError(f"expected one camera, found {len(value['intrinsics'])}")
    cam = value['intrinsics'][0]
    if not all(math.isfinite(float(v)) for v in cam['intrinsics'].values()):
        raise ValueError(f'{result_dir}/calibration.json holds non-finite intrinsics')
    res = value['resolution'][0]
    if [res[0] * factor, res[1] * factor] != list(info['source_size']):
        raise ValueError(f"resolution {res} x {factor} does not match source {info['source_size']}")

    scaled = scale_intrinsics(cam['intrinsics'], factor)
    out_calib = copy.deepcopy(calib)
    out_calib['value0']['intrinsics'][0]['intrinsics'] = scaled
    out_calib['value0']['resolution'][0] = list(info['source_size'])

    rows = read_report(result_dir, dataset_dir, factor)
    summary: dict[str, Any] = {
        'camera_model': cam['camera_type'],
        'fx': scaled['fx'], 'fy': scaled['fy'], 'cx': scaled['cx'], 'cy': scaled['cy'],
        'distortion': {k: v for k, v in scaled.items() if k not in PROJECTION_KEYS},
        'image_size': list(info['source_size']),
        'calibrated_at_downscale': factor,
        **summarise(rows),
        'source_dir': info.get('source_dir', ''),
    }

    scored = {id(r) for r in _scored(rows)}
    ordered = sorted(rows, key=lambda r: (id(r) not in scored,
                                          -r['mean_px'] if id(r) in scored else 0.0))
    out.mkdir(parents=True, exist_ok=True)
    (out / 'calibration.json').write_text(json.dumps(out_calib, indent=4) + '\n', encoding='utf-8')
    (out / 'intrinsics.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    with open(out / 'per_image_reprojection.csv', 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(ReportRow.__annotations__))
        writer.writeheader()
        writer.writerows(ordered)
    return summary


def main(argv: list[str] | None = None) -> int:
    """Command-line entry point; returns the process exit code."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', maxsplit=1)[0])
    parser.add_argument('--result', type=Path, required=True, help='basalt_calibrate result folder.')
    parser.add_argument('--dataset', type=Path, required=True, help='stills_to_euroc.py dataset folder.')
    parser.add_argument('--output', type=Path, required=True, help='Folder to write the export to.')
    args = parser.parse_args(argv)
    try:
        s = export(args.result, args.dataset, args.output)
    except (ValueError, KeyError, OSError) as e:
        print(f'ERROR: {e}', file=sys.stderr)
        return 1
    print(f"{s['camera_model']}: fx {s['fx']:.2f} fy {s['fy']:.2f} cx {s['cx']:.2f} cy {s['cy']:.2f}, "
          f"mean {s['mean_reprojection_px']:.3f} px, max {s['max_reprojection_px']:.3f} px, "
          f"{s['frames_used']}/{s['frames_detected']} frames")
    return 0


if __name__ == '__main__':
    sys.exit(main())
