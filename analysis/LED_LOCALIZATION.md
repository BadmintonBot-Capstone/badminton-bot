# LED detection to robot localisation: code map

The robot carries 4 LEDs: a red and a blue pair, red on the robot's right. The front pair is farther from the
cameras and higher than the back pair. A stereo pair of cameras finds them and works out the robot's position and
heading on the floor. This page lists which script does what. Results and test write-ups are in the notes files
listed at the end.

All scripts are in `analysis/`, run from that folder (`python robot_localize.py ...`), and need numpy and opencv
(plus matplotlib for `leds.py`). Every script's top comment gives its full usage.

## Which script to use

**To localise the robot, use `robot_localize.py` with `--fit reproj`.** It is the recommended algorithm: Kabsch picks
which detection is which LED and gives the starting pose, then the reprojection fit refines the pose. See
`LOCALIZATION_FITS_EXPLAINED.md` for why.

```
python robot_localize.py <recording> --fit reproj --cal ../config/calibration.yaml
```

- Always pass `--cal ../config/calibration.yaml` (the current 2026-12-04 calibration). The default is the older
  2026-11-25 file.
- The defaults `--rise 0.10 --front-height 0.16` describe the current robot. For the 2026-11-25 recordings, add
  `--rise 0.05 --front-height 0.22`.
- The level frame (which way is down, the floor height) currently comes from the robot itself (`--level robot`).
  Treat the results as provisional: the final method will use surveyed points with known positions, and that is not
  written yet.

| Situation | Script | Status |
|---|---|---|
| All 4 LEDs visible | **`robot_localize.py --fit reproj`** | **Use this** |
| All 4 LEDs, quick check or comparison | `robot_localize.py --fit free` (Kabsch) | Works; heading less trustworthy (see the explainer) |
| Only 2–3 LEDs visible | `robot_localize_pairs.py` (V2 result) | Experiment only: an occlusion test against recordings, not a localiser to run on its own; the calibration is hard-coded to the 2026-11-25 file |
| Check triangulated LED positions against a tape measure | `led_points.py` | Test tool |
| Tune detection thresholds, score centroids | `leds_stereo.py`, `leds_single.py`, `led_label.py`, `led_closeup.py` | Test tools |
| `leds_depth.py` | — | Old side-by-side rig only; do not use on the current rig |

`leds.py` is the detector library the others import; you don't run it for localisation. `--fit upright` and
`--fit floor` are earlier experiments that held the robot upright with the Kabsch fit, and are kept for comparison.

**Not written yet:** the intended final version, a reprojection fit with only x, z and heading free, working in the
surveyed world frame and with 2–4 LEDs.

## Pipeline

```
raw Bayer frame (each camera)
  │  leds.py           colour cells → filled regions → centroids
  ▼
2D LED centroids, red and blue, per camera
  │  robot_localize.py  match()  epipolar gate + triangulation
  ▼
3D candidate points (one per red/red or blue/blue match)
  │  robot_localize.py  best_robot()  try every 2 red + 2 blue assignment
  ▼
robot pose: x, z, heading (+ height, pitch, roll for the free fit)
     fits: free (Kabsch) │ upright │ floor │ reproj (pixel error)
     robot_localize_pairs.py: the same from only 2-3 visible LEDs
```

## Files by stage

### 1. Detection (2D, one camera at a time)

| File | What it does |
|---|---|
| `leds.py` | **The detector every other script imports.** `rgb2` makes half-res RGB straight from the Bayer mosaic. `cells` and the `leds_stereo` masks pick red or blue cells by brightness and r/b chromaticity. `regions` closes the mask (3x3), fills the outer contours so the clipped white core is included, applies the `SIZE` limits and returns unweighted (`x_unw`), brightness-weighted (`x_wtd`) and core (`x_core`) centroids. `core_centroid` finds the bright blob touching the region. Run alone, it reports on still single-camera clips. |
| `leds_stereo.py` | Holds the shared helpers `chroma`, `red_mask`, `blue_mask`, `xy` and `pick_pair` (the 36 cm spacing filter). Run alone, it searches for the colour thresholds and scores centroid accuracy against hand labels on the 2026-11-13 diffused stereo clips. |
| `leds_single.py` | The same search for single-camera clips without labels: it picks the thresholds that give the steadiest, fullest pair. Has `--vertical` for a camera on its side. |

### 2. Hand labels and visual checks

| File | What it does |
|---|---|
| `led_label.py` | Click tool for the true LED centres on frame 0, saved to `<recording>/labels/leds.csv`. `--rotate ccw` turns the display for the sideways cameras; labels are always saved in raw coordinates. Also provides `recordings()` and `load_labels()`. |
| `led_closeup.py` | Zoomed pictures of each LED: the label, the centroids, saturated pixels and the cells the closing added. |

### 3. Stereo matching and triangulation

| File | What it does |
|---|---|
| `leds_depth.py` | 3D position of a single red/blue pair on the **old side-by-side rig** (2026-11-13 clips). Uses rectified rows (`flight_common.rect` / `tri`). |
| `robot_localize.py` → `load_cal`, `match` | Current method for the **sideways rig**: undistort each camera with its own lens and keep same-colour pairs within `--epi` px of the epipolar line, 1-10 m away. Then `cv2.triangulatePoints` with no rectification. |
| `led_points.py` | Prints the robot's triangulated LED positions only, with no pose fit, in a saved level frame. Used to check triangulation against a tape measure. `--back-pair` handles a view where only the near pair is visible. |

### 4. Localisation (pose fit)

| File | What it does |
|---|---|
| `robot_localize.py` | 4-LED pose. `set_model` holds the LED layout. `best_robot` tries every 2 red + 2 blue assignment and rejects fits more than 30 deg from upright. Fits: `fit_free` (Kabsch, 6 DOF), `fit_upright` (4 DOF), `fit_floor` (3 DOF: x, z, heading) and `fit_reproj` (Kabsch start, then Levenberg-Marquardt on the pixel error of the 8 centroids). `level_from_down` and `level_from_tilt` build the gravity-aligned frame. Writes JSON, CSV and overlay pictures. |
| `robot_localize_pairs.py` | Pose from **2-4** LEDs, for when some are hidden. The robot is assumed flat, so it solves x, z and heading only. V1 is a closed-form 2D Kabsch in the floor plane. V2 refines V1 with each 3D point weighted by its triangulation covariance. Each LED is hidden in turn and the result is compared with `robot_localize.py`'s 4-LED fits. |

### Calibration used by the above

| File | What it does |
|---|---|
| `src/capture_calibration_lens.cpp` | Captures ChArUco shots in which only one camera needs to see the board, so each lens is covered to its edges. |
| `tools/stereo_calibrate_lens.py` | Fits each lens from its own shots, then fits R and T from the shared pairs. |
| `tools/mrcal_corners.py`, `tools/mrcal_to_opencv.py` | Runs the same calibration through mrcal and converts the result to the project's OpenCV YAML. |
| `config/CALIBRATION.md` | Which calibration file is current and why. |

## Conventions

- **Pixels:** full-res raw image coordinates with pixel centres on whole numbers. A half-res cell *i* covers pixels
  2*i* and 2*i*+1.
- **Axes:** OpenCV's (x right, y down, z forward), in metres.
- **Robot frame:** the origin is on the floor under the centre of the 4 LEDs. x is the robot's right, z its forward.
  Heading 0 means the robot faces away from the cameras.
- **Level frame:** y points along gravity and z is camera 1's optical axis made level. The origin is midway between
  the cameras.
- **Camera 1** = primary = M1/D1 and **camera 2** = secondary = M2/D2. The cameras are mounted on their sides, so
  pictures are rotated counter-clockwise for viewing.
- **2026-11-25 recordings** need `--rise 0.05 --front-height 0.22`. The defaults (0.10 / 0.16) describe the current
  robot.

## Typical runs

```
python robot_localize.py <recording> --fit reproj --cal ../config/calibration.yaml --tag reproj   # the one to use
python robot_localize.py <recording> --fit free   --cal ../config/calibration.yaml --tag kabsch   # comparison
python robot_localize_pairs.py <out_dir> <recording> [<recording> ...]                            # occlusion test
python led_points.py <recording> --cal ../config/calibration.yaml [--back-pair]                   # tape check
```

## Caveats

- `robot_localize.py`, `robot_localize_pairs.py` and `led_points.py` default to
  `config/calibration_2026-11-25_lens.yaml`. `config/CALIBRATION.md` says that file's lens fit was off and that
  `calibration.yaml` (2026-12-04) is now current. For new recordings, pass `--cal ../config/calibration.yaml` where
  the script accepts it (`robot_localize_pairs.py` has no `--cal` option).
- `led_points.py`'s default `--level-from` is an absolute path to a 2026-11-25 recording on one machine.
- `leds_stereo.expected_spacing` reads fx from `config/calibration.yaml`, which now belongs to the sideways rig, not
  the side-by-side rig used for the 2026-11-13 clips. The focal lengths are close, but they are not the same.

## Notes and results

| File | Covers |
|---|---|
| `LED_DETECTOR_NOTES.md` | First single-camera tests, the ring-first colour idea |
| `LED_STEREO_NOTES.md` | Diffused LEDs, threshold search, core centroid, first depth |
| `LED_TRIANGULATION_CHECK.md` | Triangulated heights and depths against tape measurements; the ~3 px epipolar error |
| `ROBOT_LOCALIZE_NOTES.md` | 4-LED fits compared (free, upright, floor, reproj); how Kabsch and the image fit work |
| `ROBOT_LOCALIZE_PAIRS_NOTES.md` | 2-3 LED localisation and occlusion results |
| `LOCALIZATION_FITS_EXPLAINED.md` | Kabsch vs reprojection fit, and epipolar error (intrinsics vs extrinsics), explained |
