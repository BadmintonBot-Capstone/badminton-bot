#!/usr/bin/env python3
"""Stereo calibration with each lens fitted from its own shots.

A copy of stereo_calibrate.py for a rig whose cameras share only part of their view (as with both cameras on their
sides). stereo_calibrate.py fits each lens only from the corners both cameras saw in the pairs, which leaves the parts
of each image outside the shared view without corners, and the distortion there unconstrained. Here:

1. Each lens (focal length, centre, distortion: M1 D1, M2 D2) is fitted from every corner that camera saw on its own:
   the lens shots from capture_calibration_lens (lens_left_*.png, lens_right_*.png in each --lens folder) plus that
   camera's image of every pair.
2. The cameras' relative position (R, T) is fitted from the corners both cameras saw in the pairs, with the lenses
   held fixed (CALIB_FIX_INTRINSIC), then rectified, as in stereo_calibrate.py.

Usage:
    python tools/stereo_calibrate_lens.py <pair_dir> <output_yaml> --lens <lens_dir> [--lens <lens_dir> ...] [--board board.yaml]
    python tools/stereo_calibrate_lens.py --shots <shot_dir> <output_yaml> [--board board.yaml]
    python tools/stereo_calibrate_lens.py (<pair_dir> | --shots <shot_dir>) <output_yaml> --intrinsics-from <calibration.yaml>
    either form: [--rational]

--shots: a folder from capture_calibration_lens with one shot number for both cameras (lens_left_NNN.png,
lens_right_NNN.png). Every image counts once towards its camera's lens; the shots with both files are the pairs.
--rational: 8 distortion coefficients (k1 k2 p1 p2 k3 k4 k5 k6, cv2.CALIB_RATIONAL_MODEL, the same model as mrcal's
LENSMODEL_OPENCV8) instead of 5. On the 2026-12-04 shots OpenCV's rational fit diverged (numerator and denominator
coefficients in the hundreds to thousands, cancelling) and the stereo fit failed: check the coefficients if used.
--intrinsics-from: extrinsics only. The lenses (M1 D1 M2 D2) are read from that calibration and held fixed; only R, T
are fitted from the pairs (--lens folders are then optional). As a check that the lenses still hold, each camera's
reprojection RMS with the fixed lenses is printed (board pose per image by solvePnP): about the RMS of the original
lens fit (0.31 / 0.33 px for 2026-12-04) means they hold; clearly more (say above 0.5 px), or errors growing towards
the edges, means a lens changed (focus, aperture, remount) and needs a full calibration. The check only works with
some close-ups reaching the image edges among the shots: far boards near the centre fit any reasonable lens (the
2026-11-25 pairs gave 0.22 / 0.25 px with both the 11-25 and the 12-04 lenses, which differ by up to 40 px at the edges).

The board comes from --board, else <pair_dir>/board.yaml, else config/board.yaml. The lens folders must have been
taken with the same board. Also prints, for each camera, how many corners fell in each 192 x 200 px tile of its
image, so gaps in coverage show.
"""

import cv2
import numpy as np
import glob
import sys
import os

from board import load_board

MIN_COMMON = 6   # corners both cameras must see for a pair to count, as in stereo_calibrate.py
MIN_LENS = 12    # corners one camera must see for its image to count towards its lens
TILE = (192, 200)


def detect(det, path):
    gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
    corners, ids, _, marker_ids = det.detectBoard(gray)
    if marker_ids is None or len(marker_ids) < 4 or ids is None:
        return None, None, gray.shape[::-1]
    return corners, ids, gray.shape[::-1]


def coverage(corner_sets, size):
    cols, rows = -(-size[0] // TILE[0]), -(-size[1] // TILE[1])
    cov = np.zeros((rows, cols), int)
    for c in corner_sets:
        for x, y in c.reshape(-1, 2):
            cov[min(int(y // TILE[1]), rows - 1), min(int(x // TILE[0]), cols - 1)] += 1
    return cov


def main():
    args = sys.argv[1:]
    lens_dirs, board_path = [], None
    shots = None
    if '--shots' in args:
        i = args.index('--shots'); shots = args[i + 1]; del args[i:i + 2]
    intrinsics_from = None
    if '--intrinsics-from' in args:
        i = args.index('--intrinsics-from'); intrinsics_from = args[i + 1]; del args[i:i + 2]
    rational = '--rational' in args
    if rational:
        args.remove('--rational')
    while '--lens' in args:
        i = args.index('--lens'); lens_dirs.append(args[i + 1]); del args[i:i + 2]
    if '--board' in args:
        i = args.index('--board'); board_path = args[i + 1]; del args[i:i + 2]
    if shots:
        if len(args) != 1 or lens_dirs:
            sys.exit(__doc__)
        pair_dir, output_path, lens_dirs = shots, args[0], [shots]
    else:
        if len(args) != 2 or not (lens_dirs or intrinsics_from):
            sys.exit(__doc__)
        pair_dir, output_path = args
    if board_path is None:
        board_path = os.path.join(pair_dir, 'board.yaml')
        if not os.path.exists(board_path):
            board_path = 'config/board.yaml'
    board, _, s = load_board(board_path)
    det = cv2.aruco.CharucoDetector(board)
    print(f"Board from {board_path}: {s['squares_x']} x {s['squares_y']}, "
          f"squares {s['square_mm']} mm, markers {s['marker_mm']} mm, {s['dictionary']}")
    corners3d = board.getChessboardCorners()

    # pairs
    if shots:
        # the shot numbers both cameras have a file for
        both = sorted(set(os.path.basename(p)[len('lens_left_'):] for p in glob.glob(os.path.join(pair_dir, 'lens_left_*.png')))
                      & set(os.path.basename(p)[len('lens_right_'):] for p in glob.glob(os.path.join(pair_dir, 'lens_right_*.png'))))
        left_paths = [os.path.join(pair_dir, 'lens_left_' + n) for n in both]
        right_paths = [os.path.join(pair_dir, 'lens_right_' + n) for n in both]
    else:
        left_paths = sorted(glob.glob(os.path.join(pair_dir, 'left_*.png')))
        right_paths = sorted(glob.glob(os.path.join(pair_dir, 'right_*.png')))
    assert len(left_paths) == len(right_paths), 'Mismatched left/right counts'
    assert left_paths, f'No pairs found in {pair_dir}'

    own = {0: [], 1: []}   # per camera: (object points, image points, source) of every image it saw the board in
    pair_obj, pair_l, pair_r = [], [], []
    size = None
    for lp, rp in zip(left_paths, right_paths):
        cl, il, size = detect(det, lp)
        cr, ir, _ = detect(det, rp)
        for cam, (c, i) in enumerate(((cl, il), (cr, ir))):
            if not shots and i is not None and len(i) >= MIN_LENS:   # with --shots every image counts below
                own[cam].append((corners3d[i.ravel()].astype(np.float32), c.astype(np.float32), 'pair'))
        if il is None or ir is None:
            print(f'  Skipping pair {os.path.basename(lp)} (board not seen by both)')
            continue
        common = np.intersect1d(il.ravel(), ir.ravel())
        if len(common) < MIN_COMMON:
            print(f'  Skipping pair {os.path.basename(lp)} ({len(common)} common corners)')
            continue
        ml, mr = np.isin(il.ravel(), common), np.isin(ir.ravel(), common)
        # both cameras' corners in the same id order
        ol, orr = np.argsort(il.ravel()[ml]), np.argsort(ir.ravel()[mr])
        pair_obj.append(corners3d[np.sort(common)].astype(np.float32))
        pair_l.append(cl[ml][ol].astype(np.float32))
        pair_r.append(cr[mr][orr].astype(np.float32))
    print(f'Using {len(pair_obj)}/{len(left_paths)} pairs for the cameras\' relative position.')
    if len(pair_obj) < 5:
        sys.exit('ERROR: need at least 5 usable pairs.')

    # lens shots
    for d in lens_dirs:
        for cam, side in ((0, 'left'), (1, 'right')):
            paths = sorted(glob.glob(os.path.join(d, f'lens_{side}_*.png')))
            used = 0
            for p in paths:
                c, i, sz = detect(det, p)
                if sz != size:
                    sys.exit(f'ERROR: {p} is {sz}, the pairs are {size}')
                if i is not None and len(i) >= MIN_LENS:
                    own[cam].append((corners3d[i.ravel()].astype(np.float32), c.astype(np.float32), 'lens'))
                    used += 1
            print(f'{d}: {used}/{len(paths)} {side} lens shots used')

    # 1. each lens from everything its camera saw
    lens = {}
    if intrinsics_from:
        fs = cv2.FileStorage(intrinsics_from, cv2.FILE_STORAGE_READ)
        fixed = {0: (fs.getNode('M1').mat(), fs.getNode('D1').mat()), 1: (fs.getNode('M2').mat(), fs.getNode('D2').mat())}
        fs.release()
        print(f'\nLenses held fixed, from {intrinsics_from}')
    for cam, name in ((0, 'Left  (camera 1, primary)'), (1, 'Right (camera 2, secondary)')):
        obj = [o for o, _, _ in own[cam]]
        img = [c for _, c, _ in own[cam]]
        n_lens = sum(src == 'lens' for _, _, src in own[cam])
        if intrinsics_from:
            M, D = fixed[cam]
            err = []
            for o, c in zip(obj, img):
                ok, rv, tv = cv2.solvePnP(o, c, M, D)
                if ok:
                    pr, _ = cv2.projectPoints(o, rv, tv, M, D)
                    err.append(np.sum((pr.reshape(-1, 2) - c.reshape(-1, 2)) ** 2, 1))
            rms = float(np.sqrt(np.mean(np.concatenate(err)))) if err else float('nan')
            label = 'RMS with the fixed lens'
        else:
            rms, M, D, _, _ = cv2.calibrateCamera(obj, img, size, None, None,
                                                  flags=cv2.CALIB_RATIONAL_MODEL if rational else 0)
            label = 'RMS'
        lens[cam] = (M, D)
        cov = coverage(img, size)
        print(f'\n{name}: {len(img)} images ({n_lens} lens shots, {len(img) - n_lens} from pairs), {label} {rms:.4f} px')
        print(f'  fx {M[0, 0]:.1f}  fy {M[1, 1]:.1f}  cx {M[0, 2]:.1f}  cy {M[1, 2]:.1f}  D {np.round(D.ravel(), 4)}')
        print(f'  corners per {TILE[0]} x {TILE[1]} px tile, {int((cov == 0).sum())} of {cov.size} tiles empty:')
        for row in cov:
            print('    ' + ' '.join(f'{v:4d}' for v in row))
    (M1, D1), (M2, D2) = lens[0], lens[1]

    # 2. relative position from the pairs, lenses fixed
    ret, M1, D1, M2, D2, R, T, E, F = cv2.stereoCalibrate(
        pair_obj, pair_l, pair_r, M1, D1, M2, D2, size, flags=cv2.CALIB_FIX_INTRINSIC)
    print(f'\nStereo RMS reprojection error: {ret:.4f}')

    R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(M1, D1, M2, D2, size, R, T, alpha=0)
    focal = P1[0, 0]
    baseline = float(np.linalg.norm(T))
    vertical = abs(P2[1, 3]) > abs(P2[0, 3])
    angle = float(np.degrees(np.linalg.norm(cv2.Rodrigues(R)[0])))
    print(f'Focal length: {focal:.1f} px (rectified)')
    print(f"Baseline:     {baseline * 1000:.1f} mm (|T|; T = {', '.join(f'{v * 1000:.1f}' for v in T.ravel())} mm)")
    print(f'Rotation between the cameras: {angle:.2f} deg')
    print(f"Rectified:    {'vertically (disparity along y)' if vertical else 'horizontally (disparity along x)'}")

    fs = cv2.FileStorage(output_path, cv2.FileStorage_WRITE)
    for name, mat in [('M1', M1), ('D1', D1), ('M2', M2), ('D2', D2),
                      ('R', R), ('T', T), ('R1', R1), ('R2', R2),
                      ('P1', P1), ('P2', P2), ('Q', Q)]:
        fs.write(name, mat)
    fs.release()
    print(f'\nCalibration saved to {output_path}')


if __name__ == '__main__':
    main()
