# Robot localisation from 4 LEDs (stereo), 2026-11-25

> **Convention changed 2026-12-04.** The cameras always see the robot's **back**: the robot faces away (heading about
> 0), the **front pair is the farther, higher one** and red is on the robot's **right**. This note was written with the
> robot taken as facing the cameras, so below "front" means the near, lower pair (now the **back**), "back" the far,
> higher pair (now the **front**), and every heading is 180 deg from the new value (-179.82 here is +0.18 now). Positions,
> spacings and fit errors are unchanged. The scripts now use the new convention; for these clips run them with
> `--rise 0.05 --front-height 0.22` (and `--back-z` instead of `--front-z`, `led_points.py --back-pair` instead of
> `--front-pair`).

First test of locating the robot model from its 4 LEDs with the stereo pair, after the cameras were remounted on
their sides and recalibrated. One clip, robot standing still. Everything is reproducible with
`analysis/robot_localize.py` (commands at the end).

## Summary

- **Detection and matching work:** all 4 LEDs found and matched between the cameras in **70/70 frames**, among about
  18 red candidate matches per frame (ceiling lights) that the stereo check and the robot's shape throw out.
- **The robot's shape comes out right:** red to blue **30.1 cm** (layout 30), front to back **46.9 cm** (47.3 with the
  5 cm rise), back pair **5.0 cm** higher than the front (5). Fit rms about **10 mm**.
- **Pose:** robot centre (on the floor, midway between the LEDs) at **x +0.04 m, z 4.659 m**, heading **-179.8 deg**
  (facing the cameras), steady to **0.3 mm** and **0.03 deg** frame to frame.
- **Camera tilt from the robot: 16.15 deg up**, against **16 deg by design**, with nothing about the design given to the
  fit. The cameras' baseline comes out **1.19 deg off level** (camera 2 lower), which the team confirms: the cameras
  are not mounted on a perfectly horizontal plane.
- **Depth is 2.5% short:** front LEDs at **4.426 m** against **4.54 m** by tape (-11.4 cm).
- **Height is 4 cm short:** the triangulated LEDs sit 37 cm below the cameras' centre; the tape heights (cameras' centre
  58 cm, front LEDs 17 cm off the floor) give 41 cm. Holding the robot on the floor at the tape heights therefore
  raises the fit rms from 10 mm to 31-42 mm, without moving the robot along the floor.
- **Both shortfalls point at the stereo geometry near the image edge** (all 4 LEDs sit about 70-120 px from the raw
  image edge, where the calibration's coverage was thinnest and every LED match is about 3 px off its epipolar line),
  or at the tape reference points; see "Open questions".

## Setup

| | |
|---|---|
| Recording | `C:\Users\justi\479_led_recordings\stereo_robot_4leds_70fps_exp4000_gain9_2026-11-25_121256_1s` |
| Frames | 70 hardware-triggered pairs, 70 fps, 1 s; no pair missing, frame counters matched |
| Camera settings | 4000 us, 9 dB, 70 fps, 1920 x 1200 BayerRG8, white balance red 1.28 / blue 2.08, gamma off (`camera_used.yaml` in the folder) |
| Cameras | Blackfly S, camera 1 = primary 25376120, camera 2 = secondary 25376121; both rotated 90 deg about their optical axes (viewed rotated counter-clockwise), tilted 16 deg up by design, baseline about 62 cm and not level |
| Calibration | `config/calibration_2026-11-25_lens.yaml` (see `config/CALIBRATION.md`): baseline 618.3 mm, rectifies vertically |
| Robot | 4 LEDs behind 1 mm frosted 3D printed domes: 2 red (473 ohm, 3.3 V) on the cameras' right, 2 blue (1043 ohm, 5 V) on the left; the robot faces the cameras |
| Layout | red to blue 30 cm (front and back pairs), front to back 47 cm, back pair 5 cm higher |
| Tape measurements | front edge of the robot 4.54 m from the cameras in level depth; front LEDs level with the front edge within about 1 cm and about 17 cm off the floor; cameras' centre about 58 cm off the floor |

## Method

All coordinates use OpenCV's axes: x right, y down, z forward, metres.

### 1. Detection (each camera, raw image)

The raw Bayer frames are not rectified or rotated; detection runs on the sensor image as recorded.

- Half resolution colour cells straight from the BayerRG mosaic (R top left, G averaged, B bottom right).
- Colour masks: red r >= 0.60 and b <= 0.15, blue b >= 0.35 and r <= 0.15 (r, b = channel / (R + G + B)), on cells
  whose brightest channel is above 50.
- 3x3 closing, outer contours filled (this takes in any clipped centre that fails the colour test), regions of 3-300
  cells kept (the dome LEDs gave 20-65 cell regions between 2.7 and 5.7 m).
- Position: the brightness weighted centroid of each region, in full resolution pixels. The bright core step is not
  used.

### 2. Matching between the cameras

Every red region in camera 1 is paired with every red region in camera 2 (blue likewise). A pair is kept when:

- camera 2's centroid lies within 6 px of camera 1's epipolar line (from the calibration's essential matrix), and
- it triangulates 1-10 m in front of the cameras.

The calibration leaves about 3 px of epipolar error for these LEDs (all four, both colours), so a 3 px gate dropped
most frames; 6 px keeps them.

### 3. Triangulation (unrectified)

The calibrated pair rectifies vertically (disparity along y), so the old row-matching code does not apply. Instead
each centroid is undistorted with its own camera's lens (`cv2.undistortPoints` with M and D), and
`cv2.triangulatePoints` with projection matrices [I | 0] and [R | T] gives the point in camera 1's frame.

### 4. Robot layout

Robot frame, origin = the **robot centre**: midway between the front and back pairs, midway between red and blue, on
the floor; x the robot's own right, y down, z its forward.

| LED | x | y | z |
|---|---|---|---|
| front red | -0.15 | -0.17 | +0.235 |
| front blue | +0.15 | -0.17 | +0.235 |
| back red | -0.15 | -0.22 | -0.235 |
| back blue | +0.15 | -0.22 | -0.235 |

Red is on the robot's **left** (-x): the robot faces the cameras, so its left is the cameras' right. The first version
put red on the robot's right, which made the only consistent solution a robot facing away, and through the 5 cm rise
tipped the level frame by about 12 deg (camera tilt 4 deg, LEDs 1.3 m below the cameras, depth -6.4%). The camera
heights (58 cm, LEDs 17 cm) and the 16 deg design tilt confirmed the corrected layout.

### 5. Choosing the 4 LEDs and fitting

For each frame, every combination of 2 red and 2 blue matches (each camera region used once, front and back tried
both ways within each colour) is fitted to the layout, and the combination with the smallest rms wins. A fit whose
robot down axis is more than 30 deg from the expected down is rejected: with only a 5 cm rise, a mirrored, upside down
robot fits 4 points almost as well, and with clutter matches present this happened in some frames before the check.

Three fits, from the least to the most known information:

| Fit | Unknowns | What is assumed |
|---|---|---|
| `free` (Kabsch) | 6: 3D rotation and translation | the layout only |
| `upright` | 4: x, y, z, heading | the robot is upright (rotation about the vertical only) |
| `floor` | 3: x, z, heading | upright, and its centre on the floor, 58 cm (camera height) below the cameras' centre |

`upright` and `floor` work in the level frame, so the level frame has to be known first.

#### How the free (Kabsch) fit works

Inputs: the 4 triangulated LEDs Q (camera 1's frame, metres; in the order front red, front blue, back red, back blue)
and the same 4 LEDs in the layout P (robot frame, table in step 4). Wanted: the rotation R and translation t with
R P_i + t as close as possible to Q_i, in the least squares sense over the 4 LEDs.

1. Centre both sets: P' = P - mean(P), Q' = Q - mean(Q).
2. Cross-covariance H = P'^T Q' (3 x 3).
3. Singular value decomposition H = U S V^T; the best rotation is R = V U^T.
4. Reflection guard: if det(V U^T) = -1 the answer would be a mirror image; the last axis is flipped,
   R = V diag(1, 1, -1) U^T.
5. Translation t = mean(Q) - R mean(P): where the layout's origin (the robot centre on the floor) lands.
6. Fit rms = sqrt(mean |R P_i + t - Q_i|^2).

R's columns are the robot's own axes (column 3 its forward direction, giving the heading; column 2 its down). The fit is
closed form: no starting guess and no iteration. It weights every direction of the 3D points equally.

### 5b. Fitting in the images instead (`--fit reproj`)

The triangulated points are not equally certain in every direction: with a 0.62 m baseline at 4.5 m, a pixel of
error moves a triangulated point about 7 times further in depth than sideways (4.5 / 0.62). The Kabsch fit treats
them as equally certain. Fitting in the images skips the 3D points and measures the error where it happens, in pixels
in each camera:

1. **Which LED is which:** the same as the free fit (step 5): the 2 + 2 matches and the front / back order that give
   the smallest Kabsch rms, with the upright check. That fixes, for each of the 4 LEDs, its detected centroid in camera
   1 and in camera 2: 8 points.
2. **Starting pose:** the Kabsch result, in camera 1's frame.
3. **Unknowns:** the robot's pose in camera 1's frame: a rotation (as a 3 number rotation vector) and a position, 6
   numbers.
4. **Residuals:** put the layout's 4 LEDs at that pose, project them into camera 1 (its own lens: M1, D1) and into
   camera 2 (through the calibration's R, T and its lens M2, D2), with `cv2.projectPoints`; the residuals are the x and
   y pixel differences from the 8 detected centroids: 16 numbers.
5. **Solve:** Levenberg-Marquardt (Gauss-Newton with an adaptive damping term) on the sum of the squared residuals,
   numerical Jacobian, up to 50 iterations; it converges in a few.
6. **Report:** the refined pose is moved into the level frame (the same level frame as the free fit, from the robot)
   and reported like the others, with the pixel rms and the 3D rms against the triangulated LEDs.

Only the 8 detected centroids, the calibration and the layout go in. No triangulated point is used in the fit itself
(only to pick which detection is which LED and to start). Every fit also reports its reprojection rms, so the two can
be compared on the same terms.

### 6. Level frame

x lateral (right), y vertical (down), z out of the cameras, x and z level; origin midway between the two cameras'
optical centres. "Down" comes from one of:

- `robot` (default): a first pass with the free fit; the robot's down axis averaged over the frames. Assumes the robot
  sits flat on the floor, so its own pitch and roll are zero here by construction.
- `mount` (`--tilt 16`): camera 1's optical axis 16 deg above level and the baseline level. This makes the robot's
  pitch and roll measurable, but the baseline turned out not to be level, so on this rig it builds the 1.2 deg baseline
  slope into the robot's "roll".

In both, z is camera 1's optical axis with its vertical part removed and x = y x z.

## Results

Means over the 70 frames. Robot centre on the floor; heading 0 = facing away from the cameras, +-180 = facing them.

| Level frame | Fit | Centre x (m) | Centre y (m, below the cameras) | Centre z (m) | Heading (deg) | Pitch / roll (deg) | Fit rms (mm) |
|---|---|---|---|---|---|---|---|
| robot | free | +0.040 | 0.540 | 4.659 | -179.82 | 0 / 0 by construction | 10.5 |
| robot | upright | +0.040 | 0.540 | 4.659 | -179.82 | 0 / 0 | 10.5 |
| robot | **floor** | **+0.040** | 0.580 (held) | **4.659** | **-179.82** | 0 / 0 | **41.7** |
| mount (16 deg, baseline level) | free | +0.079 | 0.551 | 4.657 | -179.48 | +0.15 / +1.19 | 10.5 |
| mount (16 deg, baseline level) | floor | +0.075 | 0.580 (held) | 4.658 | -179.57 | 0 / 0 | 31.0 |

Frame to frame scatter in every row: centre 0.02-0.05 mm across, 0.02 mm vertically, 0.3 mm in depth; heading 0.03 deg.

Free (Kabsch, on the triangulated points) against the fit in the images (`reproj`), robot level frame, all 70 frames:

| | Kabsch | **Fit in the images** | Difference |
|---|---|---|---|
| Robot centre x | +0.0396 m | +0.0376 m | -2.0 mm |
| Robot centre y (below the cameras) | 0.5396 m | 0.5395 m | -0.1 mm |
| Robot centre z | 4.6592 m | 4.6575 m | -1.7 mm |
| Heading | -179.82 deg | +178.76 deg (= -181.24) | 1.42 deg |
| Pitch / roll in the robot level frame | 0 / 0 (by construction) | +0.08 / -0.70 deg | |
| Reprojection rms, 8 centroids | 3.38 px | **1.52 px** | |
| Reprojection per LED, camera 1 / 2 (px) | FR 4.22 / 3.24, FB 2.59 / 4.31, BR 3.26 / 2.85, BB 2.99 / 3.19 | FR 1.66 / 1.55, FB 1.56 / 1.47, BR 1.50 / 1.49, BB 1.50 / 1.39 | |
| 3D rms against the triangulated LEDs | 10.5 mm | 12.6 mm | |
| Frame to frame scatter (x / y / z) | 0.05 / 0.02 / 0.31 mm | 0.03 / 0.02 / 0.33 mm | |
| Heading scatter | 0.03 deg | 0.01 deg | |

Each fit is best at what it minimises: the image fit halves the pixel error, Kabsch has the smaller 3D error. The
position moves by about 2 mm; the heading by 1.4 deg, because the image fit no longer lets the uncertain depth of the
LEDs (about 7 times less certain than their sideways position) pull the robot's rotation. The 1.5 px left over is the
floor set by the calibration: every LED pair is about 3 px off its epipolar line, and no rigid pose can satisfy both
cameras better than splitting that about evenly (about 1.5 px each). Depth is unchanged (-2.5%), as expected: both fits
trust the calibration's scale equally.

Triangulated LEDs (robot level frame):

| LED | x (m) | y (m, below the cameras) | z (m) | Height above the floor from 0.58 m (layout) | Epipolar (px) |
|---|---|---|---|---|---|
| front red | +0.195 | 0.370 | 4.417 | 21.0 cm (17) | 3.12 |
| front blue | -0.106 | 0.369 | 4.435 | 21.1 cm (17) | 2.78 |
| back red | +0.185 | 0.321 | 4.884 | 25.9 cm (22) | 2.91 |
| back blue | -0.115 | 0.319 | 4.901 | 26.1 cm (22) | 2.82 |

| Check | Measured | Expected | Difference |
|---|---|---|---|
| Red to blue, front / back | 30.10 / 30.06 cm | 30 | +0.1 cm |
| Front to back, red / blue | 46.97 / 46.87 cm | 47.27 (with the rise) | -0.3 cm |
| Rise of the back pair | 5.0 cm | 5 | 0.0 cm |
| Front LEDs' depth | 4.426 m | 4.54 m (tape) | **-11.4 cm (-2.5%)** |
| Robot centre's depth | 4.659 m | 4.775 m (4.54 + 0.235) | -11.6 cm (-2.4%) |
| Front LEDs below the cameras' centre | 0.37 m | 0.41 m (tape) | **-4 cm** |
| Camera tilt | 16.15 deg up | 16 deg (design) | +0.15 deg |
| Baseline slope | 1.19 deg (camera 2 lower) | not level (team) | |

## Findings

1. **Detection, matching and the shape of the fit are reliable.** Every frame gives the right four LEDs; the spacings
   come out within 3 mm of the layout; the pose is steady to well under a millimetre and a tenth of a degree.
2. **Holding the robot to the known geometry does not move it along the floor.** x, z and heading are the same in all
   three robot level fits to within 0.01 mm and 0.01 deg. The constraints change only the vertical, and the rms.
3. **The upright fit is free:** same rms as the free fit (10.5 mm), so the robot really is upright in the robot level
   frame, and it rules out the mirrored and tipped solutions by construction. It is the robust choice for tracking.
4. **The floor fit exposes a 4 cm height mismatch.** The LEDs triangulate 4 cm higher than the tape heights put them
   (camera height 0.54 m implied against 0.58 m). Forcing the tape heights raises the rms to 42 mm without changing
   the position; as a check it works (a mismatch shows up as rms), as a constraint it adds nothing until the mismatch is
   explained.
5. **Mount level frame against robot level frame:** the robot frame matches the design tilt to 0.15 deg and reveals the
   1.19 deg baseline slope. With the baseline assumed level (`--tilt 16`), that slope appears as a 1.19 deg robot roll
   and moves the lateral position by about 4 cm. Until the mount's roll is measured, the robot level frame is the
   better one on this rig.
6. **The remaining errors are in distance, not shape:** depth -2.5% and height -4 cm at about 4.5 m. The short
   distances across the robot (30 and 47 cm) come out right; the long distance to the cameras does not. That pattern
   fits a small error in the stereo geometry (the calibration's baseline direction or the lenses near the image edge)
   more than detection.
7. **The LEDs are at the edge of both images.** With the cameras tilted 16 deg up and 58 cm off the floor, the robot at
   4.5 m sits in the bottom 5% of the (rotated) view, 70-120 px from the raw edge. That is the part of the image with
   the thinnest calibration coverage, and every LED there is about 3 px off its epipolar line (the board corners
   elsewhere: 0.7 px median).
8. **Fitting in the images is the better fit for the same data:** 1.5 px instead of 3.4 px against the detected
   centroids, steadier heading (0.01 deg), position within 2 mm of Kabsch. It uses the detections directly and weights
   each direction by how well the cameras actually measure it; it would also keep an LED seen by only one camera. Its
   1.5 px floor and the -2.5% depth both come from the calibration, not the fit.

## Open questions and next steps

- **Distance check away from the edge:** record the robot nearer the middle of the frame (closer, raised, or the
  cameras temporarily tilted down) at tape-measured distances. If depth and height errors shrink well below 2.5% and
  4 cm, the image edge is the cause; more calibration shots near the edges (especially the bottom of the rotated view)
  would then fix it.
- **Tape reference points:** where exactly were the 58 cm (camera housing, lens, optical centre?) and the 4.54 m
  measured from? The origin is the midpoint between the optical centres, a few cm behind the front of the lenses.
- **Floor and mount from the board:** stereo shots of the ChArUco board lying flat on the floor give down, the camera
  height and the mount's roll independently of the robot. Then the `mount` frame can include the measured roll, and
  the robot's own pitch and roll become measurements.
- **Moving clip:** run the 15 s clip (`stereo_robot_4leds_moving_70fps_exp4000_gain9_2026-11-25_1210`) through the same
  script with the upright fit.
- **Epipolar gate:** 6 px works now; once the edge error is fixed it can come back down to 2-3 px, which cuts clutter
  matches.

## Files and commands

| File | Purpose |
|---|---|
| `analysis/robot_localize.py` | detection, matching, triangulation, level frame, fits, results and pictures |
| `<recording>/robot_localize_<tag>.json` / `.csv` | per frame pose, LEDs, rms; settings and summary in the JSON |
| `<recording>/robot_localize_<tag>_frame0.jpg` | both cameras rotated ccw, all colour regions and the fitted LEDs circled |
| `<recording>/robot_localize_<tag>_centroids_frame0.png` | the 4 LEDs in each camera, zoomed 10x: centroid (white +), other regions (thin crosses), fitted layout (green circle) |
| `config/calibration_2026-11-25_lens.yaml`, `config/CALIBRATION.md` | the calibration used and how it was made |

```
cd analysis
python robot_localize.py <recording> --rise 0.05 --front-height 0.22 --level robot --fit free    --cam-height 0.58 --back-z 4.54 --tag kabsch
python robot_localize.py <recording> --rise 0.05 --front-height 0.22 --level robot --fit reproj  --cam-height 0.58 --back-z 4.54 --tag reproj
python robot_localize.py <recording> --rise 0.05 --front-height 0.22 --level robot --fit upright --cam-height 0.58 --back-z 4.54 --tag robot_upright
python robot_localize.py <recording> --rise 0.05 --front-height 0.22 --level robot --fit floor   --cam-height 0.58 --back-z 4.54 --tag robot_floor
python robot_localize.py <recording> --rise 0.05 --front-height 0.22 --tilt 16     --fit free    --cam-height 0.58 --back-z 4.54 --tag mount_free
```

Other options: `--red r_min,b_max`, `--blue b_min,r_max`, `--size min,max`, `--epi px`, `--red-side left|right` (the
robot's own side; default right), `--cal <calibration.yaml>`.
