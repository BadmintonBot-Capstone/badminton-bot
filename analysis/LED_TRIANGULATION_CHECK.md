# LED triangulation check against tape measurements, 2026-11-25

Two 1 s stereo clips of the robot's front LEDs at the same depth and very different heights, triangulated with no pose
fit, compared with tape measurements in y (height) and z (depth). x is left out: the true lateral positions were not
measured.

## Setup

| | Floor clip | Raised clip |
|---|---|---|
| Recording | `stereo_robot_4leds_70fps_exp4000_gain9_2026-11-25_121256_1s` | `stereo_robot_4leds_70fps_exp4000_gain9_2026-11-25_144446_1s` |
| Front LEDs above the floor (tape) | 0.175 m | 1.71 m |
| Front edge from the cameras' midpoint, level depth (tape) | about 4.55 m (front LEDs within about 1 cm of the edge) | about 4.55 m |
| Where the LEDs are in the image | bottom edge of the rotated view (raw x about 70) | near the middle (raw x about 880, centre 960) |
| LEDs visible | all 4 (front pair used here) | front pair only (the back pair is hidden from below) |

Both: 70 hardware-triggered pairs at 70 fps, 4 ms, 9 dB; cameras' midpoint 0.58 m above the floor (tape); cameras tilted
16 deg up by design, baseline about 1.2 deg off level; calibration `config/calibration_2026-11-25_lens.yaml`.

## Method

`analysis/led_points.py` (floor clip as is, raised clip with `--front-pair`):

1. Each camera, raw image: colour region of each LED (red r >= 0.60, b <= 0.15; blue b >= 0.35, r <= 0.15; 3x3 closing,
   filled contours, 3-300 cells), brightness weighted centroid.
2. Red with red and blue with blue between the cameras, kept within 6 px of the epipolar line.
3. Triangulated unrectified: each centroid undistorted with its own camera's lens model, `cv2.triangulatePoints` with
   [I | 0] and [R | T].
4. Moved to the cameras' midpoint and rotated into the level frame (OpenCV axes: x right, y down, z level depth out of
   the cameras). The level frame is the one fitted on the floor clip, taking the robot as flat on the floor (camera tilt
   16.15 deg against 16 deg by design); the cameras were not moved between the clips.
5. Which detections are the robot's LEDs: on the floor clip, the 4 that fit the LED layout best; on the raised clip,
   the red and blue match 30 cm apart (within 15%) at the same height (within 5 cm). This only picks the detections; the
   coordinates are the triangulated centroids themselves.
6. Mean over the 70 frames. Expected y = 0.58 m - LED height (y is down); expected z = 4.55 m.

## Coordinates (m, from the cameras' midpoint; y + down)

| Clip | LED | x | y | z | Frame to frame std (y / z) | Epipolar error |
|---|---|---|---|---|---|---|
| Floor | front red | +0.1946 | +0.3703 | 4.4166 | 0.04 / 0.64 mm | 3.12 px |
| Floor | front blue | -0.1059 | +0.3686 | 4.4353 | 0.04 / 0.60 mm | 2.78 px |
| Raised | front red | -0.1661 | -1.1733 | 4.5086 | 2.29 / 7.65 mm | 3.73 px |
| Raised | front blue | -0.4725 | -1.1845 | 4.5169 | 0.44 / 1.36 mm | 4.18 px |

Per frame values: `led_points.csv` / `led_points.json` in each recording folder.

## Errors (triangulated - tape)

| Clip | LED | y expected | y error | z error |
|---|---|---|---|---|
| Floor | front red | +0.405 | **-3.5 cm** (higher) | **-13.3 cm (-2.93%)** |
| Floor | front blue | +0.405 | **-3.6 cm** | **-11.5 cm (-2.52%)** |
| Raised | front red | -1.130 | **-4.3 cm** | **-4.1 cm (-0.91%)** |
| Raised | front blue | -1.130 | **-5.5 cm** | **-3.3 cm (-0.73%)** |

Red to blue spacing as a check: 30.1 cm (floor) and 30.7 cm (raised) against 30.

## What the pattern says

- **z: short in both clips, three times more at the image edge than near the middle** (-2.5 to -2.9% against -0.7 to
  -0.9%), at the same depth. So the depth error depends on where the LED is in the image.
- **A tilted level frame does not explain the z difference.** Tilting the frame by an angle a changes z by about
  -y * a, and y differs by 1.5 m between the clips; closing the 8.7 cm gap that way needs a = 3.2 deg, which would also
  move every height by about 25 cm. The heights are only 3.5-5.5 cm off, so the frame is not tilted by that much.
- **y: every LED comes out 3.5-5.5 cm higher than the tape says, above and below the cameras alike.** A constant
  offset like that points at the reference height (the 0.58 m) or a small frame tilt (about 0.5 deg at 4.5 m), not at
  the stereo depth.
- **Within each pair, red and blue differ in depth by 1-2 cm** (floor 1.9 cm, raised 0.8 cm) although they are on the
  same front edge: a small depth error that also varies across the image (or the edge is not quite square to the
  cameras).

## Possible sources of error

### Depth (z)

1. **Lens model near the image edge (most likely main cause of the floor clip's extra error).** The floor clip's LEDs
   are within about 100 px of the raw image edge, where lens distortion is strongest and the calibration had the least
   coverage; the raised clip's LEDs, near the middle, are three times more accurate. Two lens models that fit the
   calibration images equally well (October's and today's) gave depths 11 cm apart at the edge.
2. **Focal length not pinned down by the board shots.** Depth scales with the focal length, and the board images allow
   about a 2% range (the two lens models differ by 2-2.5%). This would bias depth by the same percentage everywhere,
   which may be the -0.7 to -0.9% left in the middle.
3. **Relative geometry of the cameras (R, T).** Every LED is 3-4 px off its epipolar line, against 0.67 px for the
   board corners, at the middle as well as the edge. The relative rotation fitted from boards at 1.7-3.6 m does not
   quite hold at 4.5 m; an error in that rotation also shifts the disparity, at about 1 cm of depth per pixel here.
4. **Tape reference points.** The origin is the midpoint between the cameras' optical centres, which sit inside the
   cameras, a few cm behind the front of the lenses. If 4.55 m was measured from the lens fronts, the true depth from
   the optical centres is a few cm more, and the errors above slightly larger. The front LEDs are also only within
   about 1 cm of the front edge.
5. **Detection (small).** Centroids are steady to about 0.02 px (0.3-0.7 mm of depth scatter). Biases of about 0.5 px
   (clipped centres, the half pixel offsets of the colour channels in the Bayer cells) are worth about 0.5 cm. The
   raised red LED is noisier (7.7 mm) because it sits against the bright beige wall, which bleeds into its colour
   region.

### Height (y)

1. **Camera height reference.** Both clips imply the cameras' midpoint is 0.53-0.54 m above the floor, not 0.58 m.
   The optical centres can easily be 4-5 cm from where a tape meets the camera housing or mount.
2. **Level frame tilt.** The level frame comes from the robot sitting flat with a 5 cm rise between its LED pairs; a
   0.5 deg error in that gives about 4 cm at 4.5 m, the same for LEDs above and below the cameras. With both clips at
   the same depth this cannot be told apart from (1); a clip at a clearly different depth can (a tilt grows with
   depth, a height offset does not).
3. **LED height tape** (about 1 cm) and **the depth error itself**, which scales y slightly with z (about 1 cm at the
   raised height).

## Hand labels against detected centroids (frame 0)

The 4 front LED views (2 clips x 2 cameras) were labelled by hand in the debayered full resolution image (`led_label.py
--rotate ccw`, clicks in the zoom, `labels/leds.csv` in each recording) and triangulated exactly like the centroids.
Summary in `C:\Users\justi\479_led_recordings\labels_vs_centroids_frame0.json`.

| Clip | LED | Label - centroid, camera 1 / 2 (px) | Label - centroid in 3D (z) | y error, label / centroid | z error, label / centroid | Epipolar error, label / centroid |
|---|---|---|---|---|---|---|
| Floor | front red | 1.24 / 2.45 | -6.0 mm | -3.3 / -3.5 cm | -14.0 / -13.4 cm | 1.98 / 3.20 px |
| Floor | front blue | 0.29 / 0.77 | +2.9 mm | -3.6 / -3.6 cm | -11.2 / -11.5 cm | 2.30 / 2.77 px |
| Raised | front red | 2.29 / 1.27 | +13.8 mm | -4.5 / -4.3 cm | -2.7 / -4.1 cm | 3.09 / 3.67 px |
| Raised | front blue | 1.62 / 0.88 | -13.3 mm | -5.3 / -5.4 cm | -4.9 / -3.6 cm | 5.01 / 4.36 px |

- The labels sit 0.3-2.5 px from the centroids, about the precision of clicking on a 10-15 px wide glowing disc.
- **The errors against the tape are the same with hand labels:** y -3.3 to -5.3 cm (centroids -3.5 to -5.4); z -11 to
  -14 cm on the floor and -2.7 to -4.9 cm raised (centroids -11.5 to -13.4 and -3.6 to -4.1). Averaged per clip the two
  agree to within 1 cm in z and 0.2 cm in y.
- **The epipolar error stays at 2-5 px with hand labels** (mean 3.1 px, centroids 3.5 px).
- So detection is not the cause of the y and z errors or of the epipolar error: placing the LED centres by eye in the
  debayered image gives the same 3D errors. The errors come from the stereo geometry (calibration) and the tape
  references, as listed above. Hand labels move single points by up to 1.4 cm in depth, which is the label precision
  (1-2 px at about 1 cm of depth per pixel of disparity), not a better answer.

## Next tests

- **Same LEDs at 2-3 depths** (e.g. 3.5, 4.5, 5.5 m), floor and raised: separates a depth scale (same % everywhere)
  from an image position effect, and a height offset from a frame tilt.
- **More calibration pairs with the board at 3-5 m** across the view: should bring the LED epipolar error down towards
  1 px if the relative rotation is the problem.
- **Edge lens shots**: the raw left strip (bottom of the rotated view) in both cameras, close and tilted.
- **Measure the tape references** (camera height and the depth origin) to the lens centres.
