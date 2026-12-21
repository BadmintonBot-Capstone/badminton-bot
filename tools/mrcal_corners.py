#!/usr/bin/env python3
"""Detect the ChArUco board in calibration shots and write mrcal's corners file.

Usage:
    python tools/mrcal_corners.py <capture_dir> [--board board.yaml] [--out corners.vnl]

Reads lens_left_*.png and lens_right_*.png (capture_calibration_lens: one shot number for both cameras, so the same
number in both names is the same moment) and writes <capture_dir>/corners.vnl for
    mrcal-calibrate-cameras --corners-cache corners.vnl ... 'lens_left_*.png' 'lens_right_*.png'
run from inside <capture_dir>, so the file names in corners.vnl are bare names.

Format (mrcal-calibrate-cameras, "# filename x y level"): for every image with a detection, one row per inner corner
of the board, (squares_x - 1) x (squares_y - 1) rows, corner i*N_width + j at row i, column j (ChArUco corner ids use
the same order); level 0 for a detected corner; a corner not seen gets x, y = 0 0 and level -1 (mrcal skips it). An image with no detection is
one row "FILENAME - - -". Corner ids belong to the board, not the image, so the cameras being on their sides does not
change the order (mrgingham-rotate-corners is not needed).

Detection is at full resolution (the capture tool detects on a half size copy only to decide what to save). Boards
with fewer than 4 markers or MIN_CORNERS corners are treated as not detected.

Also prints, for each camera, the corners per 192 x 200 px tile (as tools/stereo_calibrate_lens.py), and the mrcal
options for this board.
"""

import glob
import os
import re
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from board import load_board

MIN_CORNERS = 6
TILE = (192, 200)


def main():
    args = sys.argv[1:]
    board_path = out = None
    if '--board' in args:
        i = args.index('--board'); board_path = args[i + 1]; del args[i:i + 2]
    if '--out' in args:
        i = args.index('--out'); out = args[i + 1]; del args[i:i + 2]
    if len(args) != 1:
        sys.exit(__doc__)
    d = args[0]
    board_path = board_path or (os.path.join(d, 'board.yaml') if os.path.exists(os.path.join(d, 'board.yaml')) else 'config/board.yaml')
    out = out or os.path.join(d, 'corners.vnl')
    board, _, s = load_board(board_path)
    det = cv2.aruco.CharucoDetector(board)
    nw, nh = s['squares_x'] - 1, s['squares_y'] - 1
    n = nw * nh

    rows = ['# filename x y level']
    size = None
    for side in ('left', 'right'):
        paths = sorted(glob.glob(os.path.join(d, f'lens_{side}_*.png')))
        used, counts, pts, shots = 0, [], [], []
        for p in paths:
            name = os.path.basename(p)
            grey = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
            if size is None:
                size = grey.shape[::-1]
            corners, ids, _, marker_ids = det.detectBoard(grey)
            if marker_ids is None or len(marker_ids) < 4 or ids is None or len(ids) < MIN_CORNERS:
                rows.append(f'{name} - - -')
                continue
            xy = {int(k): c for k, c in zip(ids.ravel(), corners.reshape(-1, 2))}
            for k in range(n):
                rows.append(f'{name} {xy[k][0]:.3f} {xy[k][1]:.3f} 0' if k in xy else f'{name} 0 0 -1')
            used += 1
            counts.append(len(xy))
            pts.append(np.array(list(xy.values())))
            shots.append(int(re.search(r'(\d+)', name).group(1)))
        cols, rws = -(-size[0] // TILE[0]), -(-size[1] // TILE[1])
        cov = np.zeros((rws, cols), int)
        for q in pts:
            for x, y in q:
                cov[min(int(y // TILE[1]), rws - 1), min(int(x // TILE[0]), cols - 1)] += 1
        print(f'{side}: board in {used}/{len(paths)} images; corners per image median '
              f'{int(np.median(counts)) if counts else 0} of {n}; {int((cov == 0).sum())} of {cov.size} tiles empty')
        for r in cov:
            print('    ' + ' '.join(f'{v:4d}' for v in r))
        if side == 'left':
            left_shots = set(shots)
        else:
            print(f'shots with the board in both cameras: {len(left_shots & set(shots))}')

    with open(out, 'w') as f:
        f.write('\n'.join(rows) + '\n')
    print(f'\nwrote {out}: {len(rows) - 1} rows')
    print(f'mrcal options for this board: --object-spacing {s["square_mm"] / 1000:.5f} --object-width-n {nw} '
          f'--object-height-n {nh}')


if __name__ == '__main__':
    main()
