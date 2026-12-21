# Robot localisation from 2-4 LEDs, and the Kabsch fit (2026-12-03 / 04)

Follows `ROBOT_LOCALIZE_NOTES.md` (4 LEDs, 2026-11-25). Covers the convention change, the 2-4 LED algorithm
(`analysis/robot_localize_pairs.py`), its test on the 2026-11-25 clips, and how the Kabsch fit works.

## Summary

- **Convention (2026-12-04):** the cameras always see the robot's **back**: the robot faces away, heading about 0. The
  **front pair** is the farther one and is **higher** than the back pair. **Red is on the robot's right**, blue on its
  left. The robot is always upright on a flat floor. Outputs: **x, z and heading** only.
- **Scope:** only LEDs that **both cameras** see (so they can be triangulated) are used; a pose needs at least 2 of
  them. LEDs seen by one camera only are ignored for now.
- **Results on the 2026-11-25 clips** (simulated occlusion, against the 4-LED fit): every case identified the right
  LEDs with no wrong or ambiguous answer. Diagonal pairs are almost as good as 4 LEDs (about 1 mm, 0.3 deg); front-only
  or back-only pairs are the worst case (about 2 cm, 3-5 deg in heading).
- **Real occlusion:** in the first ~490 frames of the moving clip the robot is so close that the back pair is out of
  camera 1's view; the algorithm still gave a pose in 49/49 sampled frames from the front pair alone.
- **The scripts now use the new convention**; defaults describe the new (unrecorded) 10 cm setup. The 2026-11-25 clips
  need `--rise 0.05 --front-height 0.22`.

## Convention and layout

Robot frame: origin = the robot centre on the floor, midway between the four LEDs; x the robot's right, y down, z its
forward (OpenCV axes). Level camera frame: x right, y down, z level depth away from the cameras, origin midway between
the two cameras' optical centres. Heading 0 = the robot facing away from the cameras along +z.

| LED | x | y (up is negative) | z |
|---|---|---|---|
| front red (FR) | +W/2 | -h_front | +L/2 |
| front blue (FB) | -W/2 | -h_front | +L/2 |
| back red (BR) | +W/2 | -(h_front - rise) | -L/2 |
| back blue (BB) | -W/2 | -(h_front - rise) | -L/2 |

| | 2026-11-25 clips | New setup (to confirm) |
|---|---|---|
| W, red to blue | 0.30 m | 0.30 m? |
| L, front to back | 0.47 m | 0.47 m? |
| rise, front above back | 0.05 m | 0.10 m |
| h_front, front LEDs above the floor | 0.22 m | ~0.15-0.16 m (top face ~15 cm; dome centre to measure) |
| Camera height | 0.58 m by tape; 0.54 m implied by the LEDs | to re-measure |

The earlier analysis (`ROBOT_LOCALIZE_NOTES.md`) took the robot as facing the cameras. In it "front" = the near, lower
pair (now **back**), "back" = the far, higher pair (now **front**), and headings differ by 180 deg. Positions, spacings
and fit errors are unchanged.

## The 2-4 LED algorithm

1. **Detect** red and blue regions in each raw image (colour masks on the Bayer cells), brightness-weighted centroids.
2. **Match** same-colour regions between the cameras: within 6 px of the epipolar line, triangulating 1-10 m away.
3. **Triangulate** each match (undistort with each camera's lens, `triangulatePoints` with [I|0] and [R|T]) and move it
   into the level frame. Each point also gets a 3x3 covariance from 1 px centroid noise (used by V2).
4. **Label front or back from height.** Colour gives red or blue.
   - With at least one front and one back LED, **relative height** decides: the higher one is the front.
   - With only the front pair or only the back pair, relative height is the same either way, and swapping them moves
     the centre by L = 47 cm with nothing else looking wrong. Here the **absolute height** decides, within half the
     rise. The reference height is learned from 4-LED frames (relative to the cameras), not from the tape.
   - A loose absolute check (6 cm) also removes most clutter: the 15-35 red matches per frame are mostly ceiling lights.
5. **Candidates:** every set of 4, 3 or 2 labelled matches, each detection used once, whose horizontal spacings fit
   the layout within 4 cm (W 30 cm, L 47 cm, diagonal 55.8 cm).
6. **Pose of each candidate (V1):** the floor-plane Kabsch fit below. For two LEDs this is the midpoint construction.
7. **Choose:** most LEDs first, then lowest covariance-weighted error. A runner-up within a small cost margin but more
   than 10 cm or 10 deg away is reported as "ambiguous".
8. **Refine (V2, optional):** least squares over x, z, heading (and a height offset held near 0) with each LED weighted
   by its covariance. Stereo depth is about 7 times less certain than lateral position at 4.5 m with a 0.62 m baseline.
9. **Output:** x, z, heading, the LEDs used, status (ok / ambiguous / none).

### Two-LED geometry (what V1 reduces to)

With m the midpoint of the two LEDs, f = (sin ψ, cos ψ) the robot's forward and r = (cos ψ, -sin ψ) its right, in
(x, z):

| Visible pair | Centre (x, z) | Heading from |
|---|---|---|
| FR + FB (front) | m - (L/2) f | red minus blue = r |
| BR + BB (back) | m + (L/2) f | red minus blue = r |
| FR + BR (red side) | m - (W/2) r | back to front = f |
| FB + BB (blue side) | m + (W/2) r | back to front = f |
| FR + BB, FB + BR (diagonal) | **m** | diagonal direction minus its layout angle |

The offset is along the robot's own axes, perpendicular to the LED line, not along the cameras' z: facing away
(f = (0, 1)) the front-pair correction subtracts 23.5 cm from z, but at 30 deg heading moving along z alone would put
the centre about 12 cm off. A heading error δ moves the centre sideways by (L/2)·sin δ for front or back pairs (3 deg:
1.2 cm), not at all for a diagonal. Recovering dz from W with Pythagoras, dz = ±√(W² - dx²), is not used: its sign is
unknown and, facing the cameras, 1 mm of error in dx becomes about 2.4 cm in dz.

## Results on the 2026-11-25 clips

Level frame and LED heights measured from all 4 LEDs of the still clip `121256` and frozen for the other clips. LEDs
were hidden before matching, in both cameras or in one; every frame stands alone (no prior pose). The reference is the
4-LED free (Kabsch) fit, which is not ground truth.

| Clip | Frames with a 4-LED reference | |
|---|---|---|
| `121256`, still | 70/70 | sets the frozen level frame, so somewhat optimistic |
| `1210`, moving by hand | 585/1050 | first ~490 frames: back pair out of camera 1's view (real occlusion) |
| `144446`, still | 0/70 | robot raised 1.71 m on boxes, only the back pair visible: not on the floor, rejected correctly; the rig also appears to have been turned between clips |

Moving clip, V1 against the 4-LED Kabsch fit (585 frames; hiding in one camera gave the same results as in both):

| Visible to both cameras | Identified | Centre x-z, median / 95% | Heading, median / 95% |
|---|---|---|---|
| all 4 | 575 + 10 partial | 0.3 / 6.5 mm | 0.01 / 0.12 deg |
| FR+FB+BR | 585 | 4.1 / 10.0 mm | 0.13 / 0.27 deg |
| FR+FB+BB | 575 + 10 partial | 3.1 / 9.1 mm | 0.17 / 0.51 deg |
| FR+BR+BB | 575 + 10 partial | 2.9 / 6.7 mm | 0.09 / 0.17 deg |
| FB+BR+BB | 585 | 4.1 / 6.2 mm | 0.16 / 0.59 deg |
| FR+BB (diagonal) | 575 (10 none) | 0.8 / 7.8 mm | 0.30 / 0.60 deg |
| FB+BR (diagonal) | 585 | 0.7 / 5.2 mm | 0.29 / 0.71 deg |
| FR+BR (red side) | 585 | 12.4 / 18.3 mm | 1.40 / 1.91 deg |
| FB+BB (blue side) | 585 | 12.0 / 14.4 mm | 1.34 / 1.69 deg |
| FR+FB (front pair) | 585 | 20.2 / 34.4 mm | 3.49 / 5.33 deg |
| BR+BB (back pair) | 585 | 18.0 / 19.4 mm | 3.10 / 3.40 deg |

- **Same-side pairs** agree with the 4-LED image (reprojection) fit's heading to 0.03-0.07 deg; their 1.4 deg gap to
  Kabsch is the unresolved Kabsch / image-fit disagreement, not necessarily an error.
- **Front-only or back-only:** heading comes from the small depth difference across 30 cm, which stereo measures
  worst; this is the weak case. Use a previous heading or odometry if better is needed.
- **V2** matches the image fit's heading to about 0.1 deg with 3-4 LEDs but is worse than V1 for front-only or
  back-only pairs. Start with V1 and decide on V2 once headings can be measured.
- **Height-label margin:** in the early moving frames the near pair sat 12 mm off its frozen height, with the switch
  at 25 mm (half the 5 cm rise). The 10 cm rise doubles the margin.
- **Not tested:** turning (the robot stayed within about 3 deg of heading 0), true accuracy (the 2.5% depth shortfall
  from the calibration remains), floor contact in the hand-moved clip.

### Open options for front-only or back-only pairs

1. Check the hidden pair's predicted positions in single-camera images (in the moving clip camera 2 still saw all 4).
2. Tracking: front and back are 47 cm apart, so a swap between frames is obvious.
3. Hardware: make the pairs different (e.g. front 30 cm wide, back 24 cm) so spacing alone identifies them.

## How the Kabsch fit works

Inputs: the layout P (robot frame) and the same LEDs measured, Q (level frame). Wanted: the rotation R and translation
t with R·P + t as close as possible to Q (least squares). For an upright robot R is a rotation about the vertical by
the heading θ, so everything happens in the (x, z) floor plane.

Worked example: still clip `121256`, 4 LEDs, new convention.

**Step 0, the two sets.**

```
 LAYOUT P (robot frame, top-down)          MEASURED Q (level frame, top-down)

        +z (robot forward)                  z (away from the cameras)
         ^                                   ^
   FB ●  |  ● FR      z=+0.235              |   FB ●        ● FR    z≈4.89  (front, higher)
         |                                   |
 --------+--------> +x (robot right)         |
         |  (origin = robot centre)          |   BB ●        ● BR    z≈4.43  (back)
   BB ●  |  ● BR      z=-0.235               |
                                             +-----------------------> x
   x=-0.15   x=+0.15                            x≈-0.11      x≈+0.19
                                       cameras are down here (z = 0), looking at the robot's back
```

| LED | P (x, z) | Q (x, z) |
|---|---|---|
| FR | (+0.15, +0.235) | (+0.185, 4.884) |
| FB | (-0.15, +0.235) | (-0.115, 4.901) |
| BR | (+0.15, -0.235) | (+0.195, 4.417) |
| BB | (-0.15, -0.235) | (-0.106, 4.435) |

**Step 1, centres.** mean(P) = (0, 0) (the four LEDs balance around the robot centre); mean(Q) = (0.040, 4.659).

**Step 2, centre both sets.** a = P - mean(P), b = Q - mean(Q). Both now sit around (0, 0) and differ only by a
rotation, plus noise.

| LED | a (x, z) | b (x, z) |
|---|---|---|
| FR | (+0.150, +0.235) | (+0.145, +0.225) |
| FB | (-0.150, +0.235) | (-0.155, +0.242) |
| BR | (+0.150, -0.235) | (+0.155, -0.242) |
| BB | (-0.150, -0.235) | (-0.146, -0.224) |

**Step 3, rotation** (`_yaw()` in `robot_localize.py`):

```
 S = Σ (b_x·a_z − b_z·a_x)     how far b is turned from a
 C = Σ (b_x·a_x + b_z·a_z)     how well b lines up with a
 θ = atan2(S, C)
```

| LED | b_x·a_z − b_z·a_x | b_x·a_x + b_z·a_z |
|---|---|---|
| FR | +0.00033 | +0.07463 |
| FB | -0.00013 | +0.08012 |
| BR | -0.00013 | +0.08012 |
| BB | +0.00071 | +0.07454 |
| sum | S = +0.00079 | C = +0.30941 |

θ = atan2(0.00079, 0.30941) = **+0.15 deg** (the script gives +0.18 from unrounded numbers): the robot faces almost
straight away. Each LED votes for an angle, weighted by its distance from the centre; `atan2` combines the votes.

**Step 4, translation:** t = mean(Q) − R(θ)·mean(P) = (0.040, 4.659) − R·(0, 0) = **(0.040, 4.659)**, the robot
centre.

**Step 5, check:** rotating FR (+0.15, +0.235) by 0.15 deg and adding t gives (0.19, 4.894), against a measured
(0.185, 4.884). The leftovers give the fit rms, about 10 mm.

### Why the translation lines up the centres

For a fixed rotation, the summed squared error is smallest when the residuals sum to zero, which is when the two
centres coincide. Centring first lets the rotation be found without knowing t; then t follows in one line.
R·mean(P) is where the layout's LED centre sits relative to the robot centre after rotating; subtracting it from where
that LED centre was measured leaves the robot centre.

```
 rotated layout, not yet moved          after adding t

   ○ ○                                       ●○ ●○
    + ← R·mean(P)                             ⊕     ← centres coincide
   ○ ○                                       ●○ ●○
              ● ●
               ⊕ ← mean(Q)            ○ = rotated layout, ● = measured
              ● ●
```

### With only some LEDs: front pair

The LED average is no longer the robot centre, and R·mean(P) does the work. This is the midpoint construction:

```
 FR + FB only: mean(P) = (0, +0.235), 23.5 cm ahead of the robot centre

        FB ●──⊕──● FR      ⊕ = mean(P)
              |
              | 0.235
              ×  robot centre (origin)
```

| | |
|---|---|
| mean(Q) of FR, FB | (0.035, 4.893) |
| θ from these two (red minus blue = (0.300, -0.017) = r) | +3.2 deg (the depth difference across 30 cm tilts it) |
| R·mean(P) = 0.235·(sin θ, cos θ) | (0.013, 0.235) |
| t = mean(Q) − R·mean(P) | **(0.022, 4.658)** |
| with all 4 LEDs | (0.040, 4.659) |

The 3.2 deg heading error swings the 23.5 cm offset sideways by 0.235·sin 3.2° ≈ 13 mm; with the pair's own average
being off, the centre lands 18 mm away. For a diagonal pair mean(P) = (0, 0), so a heading error does not move the
centre at all, which is why diagonals were the most accurate.

### The 3D version (`--fit free`)

Same steps, with step 3 done by SVD: H = aᵀ b (3x3), H = U S Vᵀ, R = V Uᵀ, and if det(R) = −1 (a mirror image) flip
V's last column. The floor-plane version cannot produce a mirror image, one more reason to use it for a robot that is
always flat on the floor.

### Further reading

- Kabsch algorithm: [Wikipedia](https://en.wikipedia.org/wiki/Kabsch_algorithm),
  [step-by-step tutorial](https://towardsdatascience.com/the-definitive-procedure-for-aligning-two-sets-of-3d-points-with-the-kabsch-algorithm-a7ec2126c87e),
  [short NumPy implementation](https://github.com/Songze1019/Kabsch).
- Epipolar geometry: [OpenCV tutorial](https://docs.opencv.org/4.x/da/de9/tutorial_py_epipolar_geometry.html),
  [Duke notes](https://courses.cs.duke.edu/fall16/compsci527/notes/epipolar-geometry.pdf) (check the transform
  direction: our code uses E = [T]x R), [Penn chapter](https://www.seas.upenn.edu/~cis580/lectures/E-matrix_chapter.pdf).
- Epipolar error as `match()` computes it: line = E·a, error = |bᵀ·line| / √(line₁² + line₂²) × fx₂, with a, b the
  undistorted normalised points in cameras 1 and 2. It only measures error across the line; error along the line
  changes depth without changing it.

## Script changes (2026-12-04)

| Script | Change |
|---|---|
| `robot_localize.py` | `--red-side` default right; `--rise` (default 0.10, front higher) and `--front-height` (default 0.16) replace the fixed 5 cm back rise and `--led-height`; `--back-z` (tape depth of the near, back pair) replaces `--front-z`; JSON and CSV carry `back_z`, `front_height`, `rise`, `red_side` |
| `robot_localize_pairs.py` | new: the 2-4 LED algorithm and the occlusion test; `--rise`, `--front-height`, `--red-side`; single-row height gate = rise / 2 |
| `led_points.py` | same layout options; `--back-pair` replaces `--front-pair` |

Checked on `121256` with `--rise 0.05 --front-height 0.22`: same centre (0.0396, 4.6592) m, rms 10.5 mm and spacings as
before, heading +0.18 deg instead of -179.82; the pairs test reproduced every earlier case under the new names;
`led_points.py --back-pair` on `144446` gave identical coordinates. A wrong `--rise` is not caught (10 cm on this clip
still fits, rms 11.8 mm instead of 10.5), so always pass the clip's own.

```
cd analysis
python robot_localize.py <recording> --rise 0.05 --front-height 0.22 --fit free --cam-height 0.58 --back-z 4.54 --tag kabsch
python robot_localize_pairs.py <out_dir> <level-frame recording> [<recording> ...] --rise 0.05 --front-height 0.22
python led_points.py <recording> --back-pair --rise 0.05 --front-height 0.22
```

Full per-frame results of the occlusion test (old naming, run before the convention change):
`C:\Users\justi\479_led_recordings\robot_localize_pairs_2026-12-03\robot_localize_pairs.json`.

## Next

- Recalibrate the cameras (planned with mrcal) to address the 2.5% depth shortfall and the ~3 px epipolar error near
  the image edges.
- Record the new layout: all 4 LEDs at 3+ tape-measured positions; headings about 0 and ±30 deg at measured angles;
  some LEDs physically covered; close range included; rig and dome-centre heights measured; rig untouched throughout.
