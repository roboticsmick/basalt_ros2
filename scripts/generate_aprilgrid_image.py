#!/usr/bin/env python3
"""Render a Kalibr-layout AprilGrid as a pixel-exact PNG for display on a monitor.

The layout matches basalt_calibrate (src/calibration/aprilgrid.cpp): tag36h11,
2-bit black border, tag id = cols * row + col with row 0 at the BOTTOM of the
image, and a black square of side tagSize * tagSpacing at every tag corner.
Every tag cell is a whole number of pixels, so edges are not resampled.

Example, full screen on a 1920x1080 monitor:
    python3 scripts/generate_aprilgrid_image.py --width 1920 --height 1080 \
        --output aprilgrid_6x6_1920x1080.png

Show the PNG at 100 percent zoom, measure the printed tag side on the screen,
and write that value as tagSize in aprilgrid.json. tagSpacing is exact.
"""

import argparse
import re
import sys
from pathlib import Path
from typing import List

import numpy as np

CODES_HEADER = (Path(__file__).resolve().parent.parent / "thirdparty" / "apriltag"
                / "ethz_apriltag2" / "include" / "apriltags" / "Tag36h11.h")
DATA_BITS = 6      # tag36h11 payload is 6 x 6
BORDER_BITS = 2    # WHY: basalt's detector is built with blackTagBorder = 2
TAG_CELLS = DATA_BITS + 2 * BORDER_BITS


def load_tag_codes(header: Path) -> List[int]:
    """Read the tag36h11 code table from the detector's own header."""
    codes = [int(c, 16) for c in re.findall(r"0x([0-9a-fA-F]+)LL", header.read_text())]
    if len(codes) != 587:
        raise ValueError(f"expected 587 tag36h11 codes in {header}, found {len(codes)}")
    return codes


def render_tag(code: int, cell_px: int) -> np.ndarray:
    """Return one tag as a uint8 image, black border included.

    Follows Kalibr's generateAprilTag: bit (6 * i + j) set means white, then
    the matrix is rotated by 180 degrees.
    """
    assert cell_px > 0, "cell_px must be positive"
    black = np.zeros((DATA_BITS, DATA_BITS), dtype=bool)
    for i in range(DATA_BITS):
        for j in range(DATA_BITS):
            black[i, j] = not code & (1 << (DATA_BITS * i + j))
    black = np.rot90(black, 2)
    cells = np.zeros((TAG_CELLS, TAG_CELLS), dtype=np.uint8)
    cells[BORDER_BITS:-BORDER_BITS, BORDER_BITS:-BORDER_BITS] = np.where(black, 0, 255)
    return np.kron(cells, np.ones((cell_px, cell_px), dtype=np.uint8))


def render_grid(cols: int, rows: int, cell_px: int, gap_px: int,
                width: int, height: int, codes: List[int]) -> np.ndarray:
    """Return the whole board, centred on a white canvas of width x height."""
    assert cols > 0 and rows > 0, "grid must have at least one tag"
    tag_px = TAG_CELLS * cell_px
    pitch = tag_px + gap_px
    board_w = cols * tag_px + (cols + 1) * gap_px
    board_h = rows * tag_px + (rows + 1) * gap_px
    if board_w > width or board_h > height:
        raise ValueError(f"board {board_w}x{board_h} px does not fit {width}x{height}")
    if cols * rows > len(codes):
        raise ValueError("grid has more tags than the tag family")

    canvas = np.full((height, width), 255, dtype=np.uint8)
    x0 = (width - board_w) // 2 + gap_px       # left edge of column 0
    y0 = (height - board_h) // 2 + gap_px      # top edge of the top row
    for row in range(rows):
        top = y0 + (rows - 1 - row) * pitch    # row 0 is the bottom row
        for col in range(cols):
            left = x0 + col * pitch
            canvas[top:top + tag_px, left:left + tag_px] = render_tag(
                codes[cols * row + col], cell_px)
    for gy in range(rows + 1):                 # corner squares in every gap crossing
        for gx in range(cols + 1):
            top = y0 - gap_px + gy * pitch
            left = x0 - gap_px + gx * pitch
            canvas[top:top + gap_px, left:left + gap_px] = 0
    return canvas


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--cols", type=int, default=6)
    parser.add_argument("--rows", type=int, default=6)
    parser.add_argument("--width", type=int, default=1920, help="Canvas width in px.")
    parser.add_argument("--height", type=int, default=1080, help="Canvas height in px.")
    parser.add_argument("--cell-px", type=int, default=0,
                        help="Pixels per tag cell; a tag is 10 cells. 0 picks the largest that fits.")
    parser.add_argument("--pixel-pitch-mm", type=float, default=0.0,
                        help="Monitor pixel pitch. Only used to print the nominal tag size.")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    import cv2  # deferred so --help works without OpenCV

    codes = load_tag_codes(CODES_HEADER)
    cell_px = args.cell_px
    if cell_px <= 0:
        # gap = 3 cells gives tagSpacing = 3 / 10 exactly
        cell_px = min(args.width // (args.cols * 10 + (args.cols + 1) * 3 + 2),
                      args.height // (args.rows * 10 + (args.rows + 1) * 3 + 2))
    if cell_px < 2:
        print("ERROR: canvas too small for this grid", file=sys.stderr)
        return 1
    gap_px = 3 * cell_px
    image = render_grid(args.cols, args.rows, cell_px, gap_px,
                        args.width, args.height, codes)
    if not cv2.imwrite(str(args.output), image):
        print(f"ERROR: could not write {args.output}", file=sys.stderr)
        return 1
    tag_px = TAG_CELLS * cell_px
    print(f"wrote {args.output}: {args.cols}x{args.rows} tags, tag {tag_px} px, "
          f"gap {gap_px} px, tagSpacing 0.3")
    if args.pixel_pitch_mm > 0:
        print(f"nominal tagSize {tag_px * args.pixel_pitch_mm / 1000:.5f} m, "
              f"measure the screen to confirm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
