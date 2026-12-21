#!/usr/bin/env python3
"""Convert a two-camera mrcal LENSMODEL_OPENCV8 calibration to the stereo YAML the rest of the project reads.

Usage:
    python tools/mrcal_to_opencv.py <camera-0.cameramodel> <camera-1.cameramodel> <output.yaml>
                                    [--extrinsics-from <calibration.yaml>]

camera-0 is camera 1 / primary / left (M1, D1), camera-1 is camera 2 / secondary / right (M2, D2), as
mrcal-calibrate-cameras numbers them from the glob order 'lens_left_*.png' 'lens_right_*.png'.

- M = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]] and D = the 8 OPENCV8 coefficients (k1 k2 p1 p2 k3 k4 k5 k6), which is
  OpenCV's rational model in OpenCV's own order: undistortPoints, projectPoints and initUndistortRectifyMap take an
  8-element D directly.
- R, T: camera-1's rt_cam_ref with camera-0 as the reference (rt_cam_ref all zero), i.e. X2 = R X1 + T in metres,
  the same convention as cv2.stereoCalibrate. --extrinsics-from takes R and T from another calibration file instead.
- R1 R2 P1 P2 Q from cv2.stereoRectify(alpha=0), as tools/stereo_calibrate.py writes them.

The .cameramodel files are read without mrcal (they are Python literals), so this runs on Windows.
"""

import ast
import sys

import cv2
import numpy as np


def read_model(path):
    m = ast.literal_eval(open(path).read())
    if m['lensmodel'] != 'LENSMODEL_OPENCV8':
        sys.exit(f"{path}: lens model {m['lensmodel']}, only LENSMODEL_OPENCV8 converts directly")
    fx, fy, cx, cy, *d = m['intrinsics']
    M = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], float)
    rt = np.array(m.get('rt_cam_ref', m.get('extrinsics')), float)
    return M, np.array(d, float).reshape(1, 8), rt, tuple(m['imagersize'])


def main():
    args = sys.argv[1:]
    ext = None
    if '--extrinsics-from' in args:
        i = args.index('--extrinsics-from'); ext = args[i + 1]; del args[i:i + 2]
    if len(args) != 3:
        sys.exit(__doc__)
    M1, D1, rt0, size = read_model(args[0])
    M2, D2, rt1, size2 = read_model(args[1])
    if size != size2:
        sys.exit('the two models have different image sizes')
    if np.abs(rt0).max() > 1e-9:
        sys.exit(f'{args[0]} is not the reference camera (rt_cam_ref not zero)')
    if ext:
        fs = cv2.FileStorage(ext, cv2.FILE_STORAGE_READ)
        R, T = fs.getNode('R').mat(), fs.getNode('T').mat().reshape(3, 1)
        fs.release()
        src = f'R, T from {ext}'
    else:
        R, T = cv2.Rodrigues(rt1[:3])[0], rt1[3:].reshape(3, 1)
        src = 'R, T from mrcal'
    R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(M1, D1, M2, D2, size, R, T, alpha=0)

    fs = cv2.FileStorage(args[2], cv2.FileStorage_WRITE)
    for name, mat in [('M1', M1), ('D1', D1), ('M2', M2), ('D2', D2), ('R', R), ('T', T),
                      ('R1', R1), ('R2', R2), ('P1', P1), ('P2', P2), ('Q', Q)]:
        fs.write(name, mat)
    fs.release()
    angle = np.degrees(np.linalg.norm(cv2.Rodrigues(R)[0]))
    print(f'{args[2]}: lenses from mrcal (OPENCV8), {src}')
    for k, (M, D) in enumerate(((M1, D1), (M2, D2)), 1):
        print(f'  camera {k}: fx {M[0, 0]:.1f} fy {M[1, 1]:.1f} cx {M[0, 2]:.1f} cy {M[1, 2]:.1f}  D {np.round(D.ravel(), 4)}')
    print(f"  T = {', '.join(f'{v * 1000:.1f}' for v in T.ravel())} mm, |T| {np.linalg.norm(T) * 1000:.1f} mm, "
          f'rotation between the cameras {angle:.2f} deg')


if __name__ == '__main__':
    main()
