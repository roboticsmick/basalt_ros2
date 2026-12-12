#!/usr/bin/env python3
"""Convert a Basalt stereo calibration into a pair of rectified camera_info YAMLs.

Writes the ROS1/ROS2 ``camera_calibration_parsers`` format used by Kalibr-era
stereo rigs: ``plumb_bob`` distortion (k1, k2, p1, p2, k3) plus stereo
rectification (R) and projection (P, with the right camera's Tx baseline term).

Basalt has no plain radial-tangential model, so cameras calibrated as
``pinhole-radtan8`` (identical to OpenCV ``rational_polynomial``) are refitted
to ``plumb_bob`` by sampling a dense pixel grid, undistorting it through the
8-coefficient model and least-squares fitting K and the 4 or 5 plumb_bob
coefficients. The fit error is printed so a bad refit is visible.

Example:
    python3 generate_stereo_camera_info.py \\
        --calib  results/calibration.yaml \\
        --output-dir results/camera_info \\
        --prefix down_camera --output-size 600 375
"""

import argparse
import json
import os
from typing import Any

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml

GRID_COLS = 64
GRID_ROWS = 40
UNDISTORT_ITERS = 100
MAX_ROUNDTRIP_PX = 0.01

# Basalt parameter order per model, used when the YAML stores raw_params.
RAW_PARAM_NAMES = {
    'kb4': ('fx', 'fy', 'cx', 'cy', 'k1', 'k2', 'k3', 'k4'),
    'pinhole': ('fx', 'fy', 'cx', 'cy'),
    'pinhole-radtan8': ('fx', 'fy', 'cx', 'cy', 'k1', 'k2', 'p1', 'p2',
                        'k3', 'k4', 'k5', 'k6', 'rpmax'),
}


def load_calib(path: str) -> dict[str, Any]:
    """Load a Basalt calibration from .yaml/.yml or .json (``value0`` root)."""
    with open(path, 'r', encoding='utf-8') as f:
        if os.path.splitext(path)[1].lower() in ('.yaml', '.yml'):
            data = yaml.safe_load(f)
        else:
            data = json.load(f)['value0']
    if 'intrinsics' not in data or 'T_imu_cam' not in data:
        raise ValueError(f'{path} is not a Basalt calibration (missing intrinsics/T_imu_cam)')
    return data


def pose_to_matrix(pose: dict[str, float]) -> np.ndarray:
    """Convert a Basalt {px,py,pz,qx,qy,qz,qw} pose to a 4x4 matrix."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([pose['qx'], pose['qy'], pose['qz'], pose['qw']]).as_matrix()
    T[:3, 3] = [pose['px'], pose['py'], pose['pz']]
    return T


def basalt_to_opencv(entry: dict[str, Any]) -> tuple[np.ndarray, np.ndarray, str]:
    """Return (K, D, model) for a Basalt intrinsics entry, D in OpenCV ordering.

    model is 'rational' (OpenCV pinhole + rational_polynomial) or 'fisheye'
    (OpenCV fisheye, identical to Basalt kb4).
    """
    intr = entry['intrinsics']
    # WHY: basalt_calibrate's YAML writer stores some models (e.g. kb4) as an
    # unnamed raw_params list, while the JSON uses named keys; a YAML input
    # failed with KeyError 'fx' until both layouts were accepted.
    if 'raw_params' in intr:
        names = RAW_PARAM_NAMES.get(entry['camera_type'])
        if names is None or len(names) != len(intr['raw_params']):
            raise ValueError(f'Cannot map raw_params for {entry["camera_type"]}')
        intr = dict(zip(names, intr['raw_params']))
    K = np.array([[intr['fx'], 0.0, intr['cx']],
                  [0.0, intr['fy'], intr['cy']],
                  [0.0, 0.0, 1.0]])
    cam_type = entry['camera_type']
    if cam_type == 'pinhole-radtan8':
        return K, np.array([intr[k] for k in ('k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6')]), 'rational'
    if cam_type == 'kb4':
        return K, np.array([intr[k] for k in ('k1', 'k2', 'k3', 'k4')]), 'fisheye'
    if cam_type == 'pinhole':
        return K, np.zeros(5), 'rational'
    raise ValueError(f'Unsupported camera type {cam_type}; calibrate with kb4 or pinhole-radtan8')


def _undistort(pix: np.ndarray, K: np.ndarray, D: np.ndarray, model: str) -> np.ndarray:
    """Pixels -> normalised image coordinates (z=1) through the source model."""
    pts = pix.reshape(-1, 1, 2)
    criteria = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, UNDISTORT_ITERS, 1e-12)
    if model == 'fisheye':
        return cv2.fisheye.undistortPoints(pts, K, D, criteria=criteria).reshape(-1, 2)
    return cv2.undistortPointsIter(pts, K, D, None, None, criteria).reshape(-1, 2)


def _project(obj: np.ndarray, K: np.ndarray, D: np.ndarray, model: str) -> np.ndarray:
    """Normalised 3D points -> pixels through the source model."""
    if model == 'fisheye':
        out, _ = cv2.fisheye.projectPoints(obj.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, D)
    else:
        out, _ = cv2.projectPoints(obj, np.zeros(3), np.zeros(3), K, D)
    return out.reshape(-1, 2)


def refit_plumb_bob(K: np.ndarray, D: np.ndarray, model: str, width: int, height: int,
                    fit_k3: bool) -> tuple[np.ndarray, np.ndarray, float, float]:
    """Fit plumb_bob (K, D5) that reproduces the given OpenCV model over the image.

    Returns (K_fit, D_fit, rms_px, max_px).
    """
    if model == 'rational' and not np.any(D):
        return K.copy(), np.zeros(5), 0.0, 0.0

    us, vs = np.meshgrid(np.linspace(0, width - 1, GRID_COLS), np.linspace(0, height - 1, GRID_ROWS))
    pix = np.stack([us.ravel(), vs.ravel()], axis=1)
    norm = _undistort(pix, K, D, model)

    # Drop pixels whose undistortion did not converge (outside the model's injective area).
    obj = np.hstack([norm, np.ones((len(norm), 1))])
    ok = np.linalg.norm(_project(obj, K, D, model) - pix, axis=1) < MAX_ROUNDTRIP_PX
    if ok.sum() < 0.9 * len(pix):
        raise RuntimeError(f'Only {ok.sum()}/{len(pix)} grid points undistort cleanly; '
                           'the radtan8 model is unstable near the image edge')
    obj, pix = obj[ok], pix[ok]

    n_dist = 5 if fit_k3 else 4
    d0 = D[:n_dist] if model == 'rational' else np.zeros(n_dist)
    x0 = np.concatenate([[K[0, 0], K[1, 1], K[0, 2], K[1, 2]], d0])

    def residual(x: np.ndarray) -> np.ndarray:
        Kx = np.array([[x[0], 0.0, x[2]], [0.0, x[1], x[3]], [0.0, 0.0, 1.0]])
        Dx = np.zeros(5)
        Dx[:n_dist] = x[4:]
        proj, _ = cv2.projectPoints(obj, np.zeros(3), np.zeros(3), Kx, Dx)
        return (proj.reshape(-1, 2) - pix).ravel()

    sol = least_squares(residual, x0, method='lm')
    err = np.linalg.norm(sol.fun.reshape(-1, 2), axis=1)
    K_fit = np.array([[sol.x[0], 0.0, sol.x[2]], [0.0, sol.x[1], sol.x[3]], [0.0, 0.0, 1.0]])
    D_fit = np.zeros(5)
    D_fit[:n_dist] = sol.x[4:]
    return K_fit, D_fit, float(np.sqrt(np.mean(err ** 2))), float(err.max())


def scale_K(K: np.ndarray, sx: float, sy: float) -> np.ndarray:
    """Rescale intrinsics for a resized image (pixel-centre convention)."""
    Ks = K.copy()
    Ks[0, 0] *= sx
    Ks[1, 1] *= sy
    Ks[0, 2] = (K[0, 2] + 0.5) * sx - 0.5
    Ks[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
    return Ks


def _fmt(values: np.ndarray) -> str:
    return '[' + ', '.join(repr(float(v)) for v in np.asarray(values).ravel()) + ']'


def write_camera_info(path: str, width: int, height: int, name: str, frame_id: str,
                      K: np.ndarray, D: np.ndarray, R: np.ndarray, P: np.ndarray) -> None:
    """Write one camera_info YAML in the Kalibr / camera_calibration_parsers layout."""
    text = (
        f'image_width : {width}\n'
        f'image_height : {height}\n'
        f'camera_name : {name}\n'
        f'frame_id : {frame_id}\n'
        f'camera_matrix : \n  rows: 3\n  cols: 3\n  data: {_fmt(K)}\n'
        f'distortion_model : plumb_bob\n'
        f'distortion_coefficients : \n  rows: 1\n  cols: 5\n  data: {_fmt(D)}\n'
        f'rectification_matrix : \n  rows: 3\n  cols: 3\n  data: {_fmt(R)}\n'
        f'projection_matrix : \n  rows: 3\n  cols: 4\n  data: {_fmt(P)}\n'
    )
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    print(f'  wrote {path}')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--calib', required=True, help='Basalt calibration.yaml or calibration.json')
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--prefix', default='down_camera',
                        help='Output files are <prefix>_left.yaml and <prefix>_right.yaml')
    parser.add_argument('--left-idx', type=int, default=0)
    parser.add_argument('--right-idx', type=int, default=1)
    parser.add_argument('--left-name', default='camera_left')
    parser.add_argument('--right-name', default='camera_right')
    parser.add_argument('--left-frame', default='stereo_down/left_optical')
    parser.add_argument('--right-frame', default='stereo_down/right_optical')
    parser.add_argument('--output-size', type=int, nargs=2, metavar=('W', 'H'),
                        help='Rescale to this resolution (default: calibrated resolution)')
    parser.add_argument('--alpha', type=float, default=0.0,
                        help='cv2.stereoRectify alpha: 0 crops to valid pixels, 1 keeps all')
    parser.add_argument('--fit-k3', action='store_true',
                        help='Also fit k3 (default leaves k3=0, matching Kalibr radtan)')
    args = parser.parse_args()

    calib = load_calib(args.calib)
    li, ri = args.left_idx, args.right_idx
    res_l, res_r = calib['resolution'][li], calib['resolution'][ri]
    assert res_l == res_r, f'left/right resolution differ: {res_l} vs {res_r}'
    w0, h0 = int(res_l[0]), int(res_l[1])
    w, h = args.output_size if args.output_size else (w0, h0)
    sx, sy = w / w0, h / h0
    if abs(sx - sy) > 1e-3:
        print(f'WARNING: non-uniform rescale sx={sx:.4f} sy={sy:.4f}')

    print(f'Calibrated at {w0}x{h0}, writing {w}x{h}')
    fitted = []
    for label, idx in (('left', li), ('right', ri)):
        K, D, model = basalt_to_opencv(calib['intrinsics'][idx])
        K_fit, D_fit, rms, mx = refit_plumb_bob(K, D, model, w0, h0, args.fit_k3)
        print(f'  {label:<5} plumb_bob refit: rms {rms:.3f} px, max {mx:.3f} px')
        if mx > 0.5:
            print(f'  WARNING: {label} refit max error > 0.5 px; try --fit-k3')
        fitted.append((scale_K(K_fit, sx, sy), D_fit))

    # Basalt stores T_imu_cam (cam -> imu). stereoRectify wants x_right = R x_left + T.
    T_r_l = np.linalg.inv(pose_to_matrix(calib['T_imu_cam'][ri])) @ pose_to_matrix(calib['T_imu_cam'][li])
    print(f'  baseline {np.linalg.norm(T_r_l[:3, 3]) * 1000:.1f} mm, '
          f't = {np.round(T_r_l[:3, 3], 4).tolist()} m')

    (K1, D1), (K2, D2) = fitted
    R1, R2, P1, P2, _, _, _ = cv2.stereoRectify(
        K1, D1, K2, D2, (w, h), T_r_l[:3, :3], T_r_l[:3, 3],
        flags=cv2.CALIB_ZERO_DISPARITY, alpha=args.alpha)

    os.makedirs(args.output_dir, exist_ok=True)
    write_camera_info(os.path.join(args.output_dir, f'{args.prefix}_left.yaml'), w, h,
                      args.left_name, args.left_frame, K1, D1, R1, P1)
    write_camera_info(os.path.join(args.output_dir, f'{args.prefix}_right.yaml'), w, h,
                      args.right_name, args.right_frame, K2, D2, R2, P2)


if __name__ == '__main__':
    main()
