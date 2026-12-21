# Stereo calibration log

One entry per calibration, newest first. Each records the rig, the capture settings, the data, the commands and the
results, so a calibration can be checked or redone later. The YAML files sit next to this one in `config/`.

---

## 2026-12-04: close-ups, checked with mrcal (active)

**Status:** **`config/calibration.yaml`** = `config/calibration_2026-12-04_opencv5.yaml` (OpenCV, 5 distortion
coefficients). The 2026-10-02 calibration it replaces is `config/calibration_before_2026-11-25.yaml` (identical to the
old `calibration.yaml`). Not yet checked against LEDs at tape-measured distances on the current rig.

**Use the intrinsics from here on;** later calibrations need only new extrinsics (below) while focus, aperture, the
lens mounting and the image format (full 1920 x 1200, no binning or ROI) stay as they are.

### Rig and board

Same rig, cameras, mounting and board as 2026-11-25 (cameras on their sides, baseline about 62 cm, ChArUco 8 x 5,
47.88 mm squares, 28 inner corners). The cross-check below shows the rig had not moved since the 2026-11-25 pairs.

### Capture

`capture_calibration_lens` (changed 2026-12-04: one shot number for both cameras, `lens_left_NNN.png` /
`lens_right_NNN.png`; a camera's image is saved with >= 12 corners, or >= 6 when the other camera qualified; shots.csv
lists every shot; numbering continues in an existing folder). Default exposure 8333 us, 12 dB; run with a low `--fps`
(e.g. 5) so the preview does not lag (frames queue up when detection is slower than the frame rate).

| Data | Shots | Images | Pairs |
|---|---|---|---|
| `data/calibration_261204/` | 351 | 217 left, 234 right | 100 shots with both (94 used for R, T) |

Close-ups of each camera on its own (closest sharp distance, tilted, covering the edges; distance not recorded), then
boards about 1.7-4.5 m away seen by both. Coverage: 3 of 60 tiles (192 x 200 px) empty per camera; the strip x > ~1760
of the raw image (the top of the counter-clockwise view) and the outer 50-100 px are thin.

### Commands

```
.\build\Release\capture_calibration_lens.exe --config config\ --output data\calibration_261204 --fps 5
python tools\stereo_calibrate_lens.py --shots data\calibration_261204 config\calibration_2026-12-04_opencv5.yaml
python tools\mrcal_corners.py data\calibration_261204                      # corners.vnl for mrcal
# in WSL, from the capture folder:
mrcal-calibrate-cameras --corners-cache corners.vnl --lensmodel LENSMODEL_OPENCV8 --focal 2260 \
  --object-spacing 0.04788 --object-width-n 7 --object-height-n 4 --outdir mrcal 'lens_left_*.png' 'lens_right_*.png'
python tools\mrcal_to_opencv.py <camera-0.cameramodel> <camera-1.cameramodel> config\calibration_2026-12-04_mrcal.yaml
```

### Results (active: OpenCV 5 coefficients)

| | Camera 1 (primary) | Camera 2 (secondary) |
|---|---|---|
| Images in the lens fit | 217 | 213 (21 with < 12 corners left out) |
| Lens fit RMS | 0.314 px | 0.333 px |
| fx, fy | 2341.6, 2344.5 px | 2362.7, 2365.0 px |
| cx, cy | 986.5, 638.8 px | 998.2, 601.0 px |
| D (k1 k2 p1 p2 k3) | -0.0883 0.4939 0.0054 0.0022 -0.4997 | -0.0742 0.2611 0.0020 0.0005 0.4063 |

| Stereo | |
|---|---|
| Stereo RMS | 0.245 px |
| T | (-12.4, -615.9, 13.4) mm, \|T\| = 616.2 mm |
| Rotation between the cameras | 4.87 deg |
| Rectification | vertical; rectified focal length 2768.5 px |
| Epipolar error on the board pairs | median 0.18 px, 95% 0.49 px |

### mrcal check (`data/calibration_261204/mrcal/`, LENSMODEL_OPENCV8, joint fit)

- RMS 0.2 px, worst 1.1 px, 5 real outliers (mrcal counts the 1945 unseen ChArUco corners as outliers too); board warp
  < 0.2 mm. Residual magnitude and direction maps show no systematic pattern where there is data (camera 2's right side
  slightly larger but not one direction): OPENCV8 / 5 coefficients are enough for these lenses.
- Projection uncertainty at 4.5 m: 0.17 px at the centre, 0.3 px at the border, up to 0.63 px in the thin x > 1760
  strip; about 6 mm (0.13%) of depth typically at 4.5 m.
- `calibration_2026-12-04_mrcal.yaml` (mrcal lenses and extrinsics) agrees with the active file: T within 2 mm, rotation
  0.62 deg (mostly camera 1's cy, 621 vs 639, traded against rotation), lens shapes within 1.3-1.7 px after removing a
  common rotation; epipolar error 0.15 px against 0.18.
- OpenCV's 8-coefficient rational model (`--rational`) diverged on these shots (numerator and denominator coefficients
  in the hundreds to thousands, cancelling, the denominator reaching zero just outside the image) and the stereo fit
  failed (baseline 2.7 m); mrcal's regularisation keeps the same model small. Use 5 coefficients with OpenCV.

### Cross-check against 2026-11-25

| 2026-11-25 board pairs, fitted with | Per-camera RMS | Stereo RMS | T (mm) | Rotation |
|---|---|---|---|---|
| 2026-11-25 lenses | 0.218 / 0.247 | 0.61 | (-14.8, -616.0, 51.4) | 4.00 deg |
| 2026-12-04 lenses | 0.227 / 0.250 | 0.31 | (-13.2, -616.1, 16.5) | 4.94 deg |

The 2026-11-25 pairs give the 2026-12-04 extrinsics again (within about 3 mm and 0.1 deg) with the new lenses: the rig
did not move; the 51 mm and the 0.7 deg of the 11-25 calibration came from its lens fit (camera 1 fx 2263 against
2342, cy 562 against 639; the 2026-10-02 fit had fx 2321, cy 623). The far pairs alone cannot tell the lenses apart
(0.22 vs 0.23 px), which is why the 11-25 lenses fitted them well and still were wrong; the 11-25 lenses fit the
2026-12-04 close-ups worse (0.39 / 0.36 px).

### Still open

- The 2026-11-25 LED clips with the new calibration: depth +1.7% (was -2.5%), red-blue spacing +1.5%, front-back
  spacing +5%, and every LED match still 2.5-2.7 px off its epipolar line (0.15-0.18 px for the board corners). With the
  rig unchanged, that points at the LED centroids (e.g. the frosted domes giving each camera a different centroid), not
  the calibration. Next: new LED clips at tape-measured distances, robot and LED pair.
- `src/core/stereo.cpp`, `analysis/leds_depth.py` and the C++ tools that rectify (`realtime`, `capture_trajectories`,
  `depth_verify`) assume a side by side pair; this calibration rectifies vertically (see 2026-11-25).
  `analysis/flight_common.py` and `flight_label.py` now read the 2026-10-02 calibration their recordings and labels were
  made with.

### Later calibrations: extrinsics only

Take 30-50 shots seen by both cameras (1.7-4.5 m, tilted, spread over the shared view) **plus a few close-ups near the
image edges** for each camera, then:

```
python tools\stereo_calibrate_lens.py --shots <shot_dir> <output.yaml> --intrinsics-from config\calibration_2026-12-04_opencv5.yaml
```

The lenses are held fixed and only R, T are fitted. Each camera's RMS with the fixed lens should stay about 0.31 / 0.33
px; clearly more (say > 0.5 px) means a lens changed and needs a full calibration. Far boards alone cannot show that.

---

## 2026-11-25: cameras on their sides, lenses from their own shots

**Status:** superseded by 2026-12-04. Its lens fit was wrong (camera 1 fx about 3.5% short, cy 77 px off; see the
2026-12-04 cross-check), which also put 39 mm into T. Saved as `config/calibration_2026-11-25_lens.yaml`; never copied to
`config/calibration.yaml`.

### Rig

| | |
|---|---|
| Cameras | 2 x Blackfly S BFS-U3-23S3C, 1920 x 1200, BayerRG8 |
| Camera 1 (M1, "left", primary) | serial 25376120, drives the trigger on Line2 |
| Camera 2 (M2, "right", secondary) | serial 25376121, triggered on Line3 |
| Mounting | both cameras rotated 90 deg about their optical axes and tilted slightly up; the baseline runs along the image y axis, so the pair rectifies **vertically** (disparity along y) |
| Baseline | tape: about 62 cm; calibration: 618.3 mm |
| Trigger check | `preview --stereo` at 20 and 70 fps: every pair matched, cameras within about 4 us. 100 fps for both cameras at full resolution loses pairs (USB bandwidth, not the disk) |

### Board

`config/board.yaml` (copied into each capture folder): ChArUco 8 x 5 squares, DICT_4X4_50, squares 47.88 mm, markers
35.96 mm (calipers, 2026-09-30), 28 inner corners.

### Capture

Both tools take these settings from their own defaults, not from `camera.yaml` (which sets 50 fps, 3000 us, 12 dB):

| | |
|---|---|
| Frame rate | 20 fps |
| Exposure | 8333 us (flicker free under the 60 Hz room lights) |
| Gain | 12 dB |
| Resolution, format, white balance | from `config/camera.yaml`: 1920 x 1200, BayerRG8, red 1.28 / blue 2.08, gamma off |

| Data | Tool | Saved | Used |
|---|---|---|---|
| `data/calibration_images_2026-11-25/` | `capture_calibration` (pairs: saved when both cameras see >= 6 of the same corners) | 63 pairs | 53 pairs for R, T (10 had < 6 common corners); each camera's own corners also go into its lens fit |
| `data/calibration_lens_2026-11-25/` | `capture_calibration_lens` (each camera on its own: saved when it sees >= 12 corners) | 104 left, 86 right | 104 left, 77 right |

The pairs only cover the part of each image both cameras see, which with the cameras on their sides leaves the top of
camera 1, the bottom of camera 2 and the left strip of both without corners. The lens shots fill those in.

### Commands

```
.\build\Release\capture_calibration.exe      --config config\ --output data\calibration_images_2026-11-25
.\build\Release\capture_calibration_lens.exe --config config\ --output data\calibration_lens_2026-11-25
python tools\stereo_calibrate_lens.py data\calibration_images_2026-11-25 config\calibration_2026-11-25_lens.yaml --lens data\calibration_lens_2026-11-25
```

`tools/stereo_calibrate_lens.py` (a copy of `stereo_calibrate.py`): 1. each lens (M, D) from every corner that camera
saw, in its lens shots and its half of each pair; 2. R, T from the pairs with the lenses fixed
(`CALIB_FIX_INTRINSIC`); 3. `stereoRectify(alpha=0)`. Python OpenCV 5.0.0 (the C++ tools build against OpenCV 4.12.0;
the calibration file and lens model are the same in both).

### Results

| | Camera 1 (primary) | Camera 2 (secondary) |
|---|---|---|
| Images in the lens fit | 166 (104 lens shots, 62 pair halves) | 114 (77 lens shots, 37 pair halves) |
| Lens fit RMS | 0.216 px | 0.234 px |
| fx, fy | 2262.8, 2265.1 px | 2316.7, 2319.2 px |
| cx, cy | 938.0, 561.8 px | 987.1, 565.0 px |
| D (k1 k2 p1 p2 k3) | -0.0843 0.3476 -0.0020 -0.0028 -0.1663 | -0.0864 0.2790 -0.0015 -0.0011 0.3122 |
| Empty 192 x 200 px tiles (of 60) | 1 | 3 (thin: bottom row, right column) |

| Stereo | |
|---|---|
| Stereo RMS | 0.613 px |
| T | (-14.8, -616.0, 51.4) mm, \|T\| = 618.3 mm |
| Rotation between the cameras | 4.00 deg |
| Rectification | vertical; rectified focal length 2864.7 px |

### Checks

Triangulating the board corners of the 53 pairs (unrectified: undistort each camera, `triangulatePoints` with
[I|0] and [R|T]):

| | Pairs only (`calibration_2026-11-25.yaml`) | **Lens shots + pairs (`calibration_2026-11-25_lens.yaml`)** |
|---|---|---|
| Square size (true 47.88 mm) | 47.83 mm (-0.09%) | 47.85 mm (-0.06%) |
| Spread of square sizes | 0.66% | 0.71% |
| Board flatness (rms from best plane) | 0.61 mm | 0.59 mm |
| Epipolar residual, median / 95% | 0.57 / 2.15 px | 0.67 / 2.39 px |
| Boards at | 1.67-3.58 m | 1.67-3.56 m |

These pairs also fitted R and T, so this is a consistency check, not an independent one. Both agree inside the
shared view; the lens-shot version is the one constrained near the image edges.

Still to do: LEDs at tape-measured distances (e.g. 3 m and 5 m), near the centre and near the edges: triangulated
spacing against the 30 cm on the rig, depth against the tape.

### Other files from this session

- `config/calibration_2026-11-25.yaml`: pairs only (`tools/stereo_calibrate.py`), lens fits from the shared view
  only (20 and 24 empty tiles; k3 -0.44 / -0.04). Kept for comparison; don't use.
- `config/calibration_before_2026-11-25.yaml`: backup of the 2026-10-02 calibration.

### Compared with the 2026-10-02 calibration (side by side rig)

| | 2026-10-02 | 2026-11-25 | Change |
|---|---|---|---|
| Camera 1 fx, fy | 2321.3, 2316.6 | 2262.8, 2265.1 | -2.5%, -2.2% |
| Camera 1 cx, cy | 931.1, 623.0 | 938.0, 561.8 | +7.0, **-61.3** px |
| Camera 1 D | -0.0858 0.2468 0.0052 -0.0022 0.0675 | -0.0843 0.3476 -0.0020 -0.0028 -0.1663 | |
| Camera 2 fx, fy | 2361.3, 2356.8 | 2316.7, 2319.2 | -1.9%, -1.6% |
| Camera 2 cx, cy | 984.8, 559.9 | 987.1, 565.0 | +2.3, +5.1 px |
| Camera 2 D | -0.0588 0.1014 -0.0023 -0.0011 0.7903 | -0.0864 0.2790 -0.0015 -0.0011 0.3122 | |
| Baseline | 504.3 mm | 618.3 mm | cameras remounted |
| Rotation between the cameras | 1.89 deg | 4.00 deg | cameras remounted |

Same pixel, old model against new: camera 1's rays differ by 1.25-1.83 deg across the image (mostly the cy shift:
61 px / 2263 px = 1.55 deg), camera 2's by 0.13-0.54 deg. Distortion alone (same camera matrix) moves a pixel by
0-3 px at the edges and 9 px (camera 1) / 3 px (camera 2) in the corners; the centre is the same.

Rotating a camera does not change its lens, so differences this size mean either a lens or focus was moved when the
cameras were remounted, or the October fit was less well constrained (it had no lens shots). The focal lengths came
down by about 2% in both cameras, about the size of the 2.9% depth shortfall seen with the October calibration
(`analysis/LED_STEREO_NOTES.md`); whether that is the cause is open until the LED check above.

### What uses this file

The pair now rectifies vertically. `analysis/flight_common.py` (`rect`, `tri`), `analysis/leds_depth.py` (row gate)
and `src/core/stereo.cpp` assume a side by side pair (same row, disparity along x) and need to triangulate unrectified
(undistort each camera, `triangulatePoints` with [I|0] and [R|T], epipolar check) before using this calibration.
Results come out in camera 1's frame; a level frame (x lateral, y vertical, z level with the floor, origin midway
between the cameras) needs the "up" direction, e.g. from `solvePnP` on the board lying flat on the floor.
