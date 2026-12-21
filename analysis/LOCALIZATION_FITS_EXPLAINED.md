# Kabsch fit, reprojection fit and epipolar error, explained

This page explains how the robot pose fits in `robot_localize.py` and `robot_localize_pairs.py` work and how they
differ, and what epipolar error is. For which file does what, see `LED_LOCALIZATION.md`.

Both pose fits start from the same inputs:

- **8 detections:** the 2D centroids of the 4 LEDs, seen by 2 cameras.
- **The layout:** the 4 LED positions **P₁…P₄** in the robot's own frame (30 cm red to blue, 47 cm front to back,
  front pair higher).
- **The calibration:** each camera's lens (M1 D1, M2 D2) and camera 2's position and rotation relative to camera 1
  (R_s, T_s).

Both look for the robot's pose: a rotation **R** and a position **t**. They differ in **where they measure the error**
they minimise.

---

## 1. Kabsch fit (`--fit free`)

The Kabsch fit runs in two separate steps.

**Step A: triangulate each LED on its own.** An LED's centroid in camera 1 defines a ray from camera 1, and its centroid
in camera 2 defines a ray from camera 2. `cv2.triangulatePoints` returns the 3D point where the two rays come closest.
Noise and calibration error mean the rays never quite meet; ours miss by about 3 px. The result is 4 independent 3D
points **Q₁…Q₄**.

**Step B: fit the rigid layout to those 4 points.** Find the R and t that minimise

    Σᵢ ‖ R·Pᵢ + t − Qᵢ ‖²        (metres²)

This has an exact closed-form solution (`fit_free`, `robot_localize.py`):

1. Subtract each set's mean: P′ = P − mean(P) and Q′ = Q − mean(Q). The translation then drops out of the problem.
2. Form the 3×3 cross-covariance H = Σ P′ᵢ Q′ᵢᵀ.
3. Take the SVD H = U S Vᵀ. The best rotation is R = V Uᵀ. If det(V Uᵀ) = −1, the answer is a mirror image, so the
   last axis is flipped.
4. t = mean(Q) − R·mean(P).

It needs no starting guess and no iteration, and it cannot get stuck.

**What it gets wrong.** The triangulated points are not equally certain in every direction. Depth comes from the
small difference between two viewing angles. With a 0.62 m baseline at about 4.5 m, one pixel of error moves a point
about **z / B ≈ 7× further in depth than sideways**. Each Qᵢ's uncertainty is therefore a long, thin cigar along the
viewing direction, not a ball. Kabsch counts a millimetre of error the same in every direction, so the large, noisy
depth errors get as much say as the precise sideways positions, and they can twist the fitted rotation.

Step A also triangulates each LED **without knowing the other three exist**. The rays' miss is split arbitrarily for
each point. Step B only applies "these four points form a rigid object" afterwards, when that information is already
gone.

---

## 2. Reprojection-error fit (`--fit reproj`)

### Which direction does it go?

The **goal** is the same as Kabsch's: pixels in, 3D pose out. The difference is the **method**:

- **Kabsch** converts pixels into 3D (triangulation), then compares in 3D: "are these 3D points where the layout
  says?"
- **Reprojection** guesses a 3D pose, converts it into pixels (projection), then compares in pixels: "would this pose
  produce the dots we saw?" It adjusts the guess and repeats.

It is guess-and-check, like solving x² = 10 by trying x = 3 (9, too small), then 3.2 (10.24, too big), and so on. You
only ever square, never take a square root, yet the result is x. The answer is 3D either way. What changes is **where
the comparison happens**, and that matters because the detection noise is the same size in every direction in pixels
but not in 3D.

### The idea

Picture a 3D wireframe of the robot's 4 LEDs. Put it at a guessed pose and draw where its LEDs would appear in each
camera's image. Then move and turn the wireframe until those drawn dots sit on top of the detected dots, in both images
at once. The pose at which they line up best is the answer.

There is **no separate triangulation step.** 3D information comes only from requiring one rigid 4-LED object to line
up with both images together. This is a small bundle adjustment with known structure, also called multi-camera PnP.

### The pieces

| | |
|---|---|
| **Unknowns (6)** | Rotation as a rotation vector (rx, ry, rz) and position (tx, ty, tz), in camera 1's frame |
| **Model** | LED i sits at Xᵢ = R·Pᵢ + t in camera 1's frame |
| **Prediction, camera 1** | π(M1, D1, Xᵢ): project with camera 1's lens, distortion included |
| **Prediction, camera 2** | π(M2, D2, R_s·Xᵢ + T_s): move into camera 2's frame, then project with its lens |
| **Residuals (16)** | predicted − detected pixel, x and y, for 4 LEDs × 2 cameras (`reproj_residuals`) |
| **Cost** | sum of the 16 squared residuals, in pixels² |

There are 16 measurements and 6 unknowns, so 10 are redundant. The rigid layout is what ties them together.

### How the solver moves the pose (`fit_reproj`)

Projection is nonlinear (division by depth, lens distortion), so there is no closed form. Levenberg–Marquardt
improves the pose step by step:

1. **Start** from the Kabsch pose, which is already close.
2. **Residuals:** project, then subtract the detections. This gives the vector r of 16 numbers.
3. **Jacobian:** nudge each of the 6 pose numbers by 10⁻⁶ in turn, reproject, and record how much each of the 16
   residuals changes. The result is a 16 × 6 table J: "if I turn the robot this way, these pixels move this much".
4. **Step:** if the projection were linear, the best change δ would solve the small least-squares problem
   (JᵀJ) δ = −Jᵀ r (Gauss–Newton). LM adds damping, (JᵀJ + λ·diag(JᵀJ)) δ = −Jᵀ r.
5. **Accept or reject:** if the new cost is lower, keep the step and reduce λ (bolder steps, close to Gauss–Newton).
   Otherwise discard it and raise λ (shorter, more cautious steps, like gradient descent).
6. **Repeat** until the step is negligible. It usually takes a few iterations, at most 50.

```
pose = kabsch_pose
for it in range(50):
    r = project(layout at pose) - detections      # 16 numbers
    J = d r / d pose                              # 16 x 6, by finite differences
    step = solve((JᵀJ + λ·diag(JᵀJ)), -Jᵀr)
    if cost(pose + step) < cost(pose): pose += step; λ /= 10
    else:                              λ *= 10
```

### Why it weights depth correctly without being told to

**What gets moved in this example.** Neither the detections nor the real robot. This is a thought experiment about
the *model*: take the LED as the fit's current pose places it in 3D, move it, and ask how far its *predicted* pixels
move. That is exactly what the Jacobian (step 3 above) measures. The detections stay fixed throughout.

Take one LED at z = 4.5 m with f ≈ 2300 px and B = 0.62 m:

- **Move the predicted LED 1 cm sideways.** In each camera it moves u = f·x/z → f/z = 511 px/m, so about **5 px**.
  The residuals change a lot.
- **Move the predicted LED 1 cm in depth, along camera 1's line of sight.** Camera 1's pixel does not move at all.
  Camera 2's moves by the change in disparity, d = f·B/z → f·B/z² = 70 px/m, so about **0.7 px**. The residuals barely
  change.

The ratio is (f/z) / (f·B/z²) = **z / B ≈ 7**.

**The same fact in two directions.** Triangulation goes pixels → 3D. Projection goes 3D → pixels. They are inverses:

| Direction | Sideways | Depth |
|---|---|---|
| **Pixels → 3D** (triangulation, what Kabsch sees): 1 px of detection error becomes | 2 mm | **14 mm** |
| **3D → pixels** (projection, what the reprojection fit sees): 1 cm of movement becomes | 5 px | **0.7 px** |

So depth error does grow faster than lateral error, in the pixels → 3D direction, and it grows with z²: at 9 m the
ratio is 14×. The reprojection fit works in the opposite direction, where the same geometry appears as depth being hard
to *see*.

**Why that is "automatic" weighting.** Detection noise is about the same size in pixels in every direction, say ±1 px.
Judge both fits by how each treats that same ±1 px of noise:

- **Kabsch (metres):** the noise reaches Kabsch as about 2 mm of sideways disagreement and about 14 mm of depth
  disagreement. Kabsch minimises metres², so the 14 mm term dominates, and it tilts the robot to reduce depth
  disagreements that are only noise. Large, untrustworthy numbers get the most influence.
- **Reprojection (pixels):** the same noise reaches it as about 1 px in each direction. Removing 14 mm of depth
  disagreement gains about 1 px, the same as fixing 2 mm sideways. Each direction counts in proportion to how well it
  is actually measured.

Nobody has to put the number 7 (or 14 at 9 m) into the reprojection fit. It comes out of the projection math at
whatever distance and image position the LED happens to be. Kabsch would need weights computed per LED to match it,
which is what V2 in `robot_localize_pairs.py` does with each point's covariance.

### "Isn't it good that Kabsch works hard on depth?"

No. A fit cannot make the measurements more accurate. It can only decide **how much to trust each one**. "Minimising
depth error" in Kabsch means bending the pose until it agrees with the triangulated depths, and those depths are the
noisiest numbers available. The more weight they get, the more noise ends up in the answer.

An analogy: two people measure a room, one with a laser (±1 mm) and one by pacing (±10 cm). Averaging them equally is
worse than the laser alone. You weight each measurement by how precise it is (by 1/variance, in statistics). Kabsch
weights its triangulated coordinates equally, even though depth is the pacing and sideways is the laser.

A worked case: the robot's true heading is 0, and 1 px of noise in camera 2 makes one back LED triangulate 14 mm too
far away.

- **Kabsch** sees a 14 mm mismatch and turns the robot to reduce it. Turning moves the front pair sideways against the
  back pair, which is about 8 mm per degree, but Kabsch counts those millimetres no more heavily than the depth
  millimetres it gains. It settles part of the way round, with a heading error caused by 1 px of noise.
- **Reprojection** sees a 1 px mismatch. Turning the robot by 1° to fix it would shift the front pair about 4 px
  sideways relative to the back pair, against detections that are measured precisely. It barely turns.

**"In principle" means:** when detection noise is random and about the same size in every direction in pixels,
minimising pixel error is the maximum-likelihood estimate, the most accurate answer the data allow. Kabsch is optimal
only when the 3D errors are the same size in every direction, and stereo triangulation never gives that. Two limits:
neither fit removes *biases* such as the ~2.5 px epipolar miss, and there is no ground truth yet. The evidence that the
reprojection heading is the better one is that it agrees with the independent same-side-pair estimates.

### Why the heading moved by 1.4°

With the robot facing away (heading 0), rotating it by a small angle θ moves the LEDs in two ways:

- **The front pair shifts sideways relative to the back pair** by L·θ = 0.47 m·θ. Sideways shifts are well measured.
- **The red side moves nearer the cameras and the blue side farther** (or the opposite) by W·θ = 0.30 m·θ. Depth
  differences are about 7× worse.

Kabsch takes heading from both cues with equal weight in metres, so the noisy red-to-blue depth difference pulls on it.
The reprojection fit relies mostly on the sideways front-to-back shift. That explains why the two disagree on heading
(1.4°) while agreeing on position (2 mm). The same-side LED pairs in `robot_localize_pairs.py`, which measure only the
sideways front-to-back cue, agree with the reprojection heading to within 0.03–0.07°.

### What it cannot fix

The reprojection fit corrects the *weighting*. It cannot correct *bias*: if the calibration or the centroids are
consistently wrong, both fits inherit it. The epipolar error in section 4 is the clearest example. When the two
cameras' detections of one LED cannot come from a single 3D point, no pose can put the drawn dot on both detected dots.
The best it can do is miss by about half in each image, which is why the reprojection rms stops at about 1.5 px rather
than near 0.

---

## 3. Side by side

| | Kabsch (free) | Reprojection fit |
|---|---|---|
| Error measured in | metres, on the triangulated points | pixels, on the raw detections |
| Rigid layout applied | after triangulating each LED | while estimating 3D (jointly) |
| Depth vs sideways weighting | equal (wrong by ~7×) | correct, automatically |
| Lens distortion | removed before triangulating | applied in the forward model |
| Solver | closed form (SVD), exact | iterative (LM), needs a start |
| Can fail by | mismatched or mirrored LEDs | bad start or local minimum (Kabsch start prevents this) |
| Cost | trivial | tens of projections per iteration (still fast) |

**Results** (`ROBOT_LOCALIZE_NOTES.md`, 70 frames, 2026-11-25 calibration):

| | Kabsch | Reprojection |
|---|---|---|
| Reprojection rms, 8 centroids | 3.38 px | **1.52 px** |
| 3D rms against the triangulated LEDs | **10.5 mm** | 12.6 mm |
| Position | — | within ~2 mm of Kabsch |
| Heading | −179.82° (old convention) | 1.42° different |
| Heading scatter, frame to frame | 0.03° | **0.01°** |

Each fit wins on the quantity it minimises. The reprojection fit's heading agrees with the independent same-side-pair
estimates; the Kabsch heading does not.

**Middle ground already in the code:** V2 in `robot_localize_pairs.py` keeps the 3D points but weights each one by
the inverse of its triangulation covariance (its error cigar). To first order this is equivalent to the reprojection
fit.

**Suggested next step:** a reprojection fit with only x, z and heading free, the robot held flat at its known floor
height. It would combine the flat-floor assumption with correct pixel weighting and would also work with 2–3 visible
LEDs.

### Precision vs accuracy: what the fit choice changes

- **Precision** (frame-to-frame scatter) is already very good on the still clips with either fit: about 0.3 mm in depth
  and 0.01–0.03° in heading. Centroids are steady to about 0.02 px, so random noise is tiny. The fit choice hardly
  matters for precision there. It will matter more on a moving robot (motion blur, more noise).
- **The 1.4° heading difference is not noise.** It is the same in every frame, so it is a difference in *bias*: the two
  fits spread the same systematic inconsistencies (the ~2.5 px epipolar miss, a front-back spacing that triangulates
  ~5% long) differently. The fit choice therefore changes heading *accuracy* by about 1.4°. Which fit is closer to the
  truth cannot be proven without ground truth; the same-side-pair agreement favours reprojection.
- **Position accuracy is barely affected by the fit** (2 mm between the two). Calibration and the measurement
  references limit it:

| Error source | Size at ~4.6 m | Kind |
|---|---|---|
| Depth scale from the calibration (focal length, lens model) | −2.5% with the 2026-11-25 calibration, +1.7% with 2026-12-04: **8–12 cm** | scale, grows with distance |
| LEDs near the image edge (lens model there) | −11 to −14 cm in depth vs −3 to −5 cm mid-image (2026-11-25 calibration) | varies across the image |
| Camera height / optical-centre reference | 4–5 cm (0.53–0.54 m implied vs 0.58 m tape) | offset |
| Level-frame tilt | ~4 cm per 0.5° at 4.5 m | grows with distance |
| Epipolar inconsistency, along-the-line part | unknown; ~1 cm per px of disparity | bias |
| **Choice of fit** | **~2 mm position, 1.4° heading** | bias |

**Which errors can rig-to-world (the level frame) explain?** Rig-to-world is a rigid transform: a rotation (which way
is down, which way is forward) plus an origin (camera height, where depth is measured from). A rigid transform moves
and turns the whole reconstructed scene but **cannot change any distance inside it**.

| Error | Can rig-to-world cause it? |
|---|---|
| Height off by 4–5 cm | **Yes.** A wrong height reference is a constant offset; a tilt error grows with depth (~4 cm per 0.5° at 4.5 m). |
| Absolute heading against the room | **Yes.** "Forward" is defined as camera 1's axis made level; a yaw between that and the court's lines adds directly to every heading. |
| Depth to the robot off by a constant few cm | **Yes, partly.** The optical centres sit a few cm behind the lens fronts, where a tape is usually measured from. |
| Depth scale off by a percentage (+1.7% / −2.5%) | **No.** Scale is a distance. |
| LED spacings wrong (front-back +5%, red-blue +1.5%) | **No.** Distances between LEDs do not depend on the frame. |
| Worse at the image edge than mid-image | **No.** A rigid transform treats every point the same. |
| Epipolar error | **No.** It involves only the two cameras. |

One link between them: `--level robot` takes "down" *from the robot's own LED fit*. The front pair is 5 cm higher over
47 cm (about 6°). If triangulation stretches that length by 5%, the apparent slope changes by about 0.3°, which gives
about 2.4 cm of height error at 4.5 m. So with this option, rig-to-world errors can be *caused by* camera calibration
errors.

**Separate the two with a test:** first check quantities that rig-to-world cannot affect, such as LED spacings and the
distance between two tape-measured robot positions. Errors there belong to the camera calibration (intrinsics, stereo
extrinsics) or to the LED centroids. Once those are right, the offsets left in absolute positions and headings belong to
rig-to-world.

**Three shapes of depth error.** Depth comes from z = f·B / d (focal length × baseline / disparity). Different
mistakes give errors that grow differently with distance:

| Cause | Depth error Δz | At 4.5 m → 9 m |
|---|---|---|
| Reference mismatch: tape measured from the lens front, depth from the optical centre (no triangulation involved) | **constant** | 3 cm → 3 cm |
| Focal length or baseline off by k% | **∝ z** (scale) | 1.7% → 7.7 cm → 15 cm |
| Constant disparity error δd (toe-in angle, principal point along the baseline, centroid bias along the epipolar line) | **∝ z²**: z²·δd / (f·B) | 1 px → 1.4 cm → 5.7 cm |
| Random centroid noise (precision, not accuracy) | ∝ z², random sign | — |

With ground truth at 3 or more depths, fitting Δz = a + b·z + c·z² separates them: a is the reference, b the scale, c
the disparity bias.

**Measuring accuracy needs ground truth:** the robot at tape-measured floor marks at 2–3 depths (e.g. 3.5, 4.5 and
5.5 m) and a few known headings (aligned to tape lines), with the 2026-12-04 calibration, both fits compared. Error
that grows with depth is a scale problem (calibration); a constant error is a reference offset.

---

## 4. Epipolar error

### What it is

A pixel in camera 1 does not fix a 3D point. It fixes a **ray**: every point at any depth that projects onto that
pixel. Seen from camera 2, that ray appears as a **line** in camera 2's image, the **epipolar line**. Wherever the LED
really is along the ray, camera 2 must see it somewhere on that line.

**Epipolar error** is the distance, in camera 2 pixels, from camera 2's detection to that line. In
`robot_localize.match()`:

    line  = E · a                 a: camera 1 point, undistorted to normalised coordinates
    error = |bᵀ · line| / √(line₁² + line₂²) × fx₂        b: camera 2 point, same
    E = [T_s]× · R_s              the essential matrix, built from the stereo extrinsics

A non-zero error means the two rays do not intersect: there is no 3D point that both detections can come from.

On this rig, camera 2 sits about 616 mm along camera 1's y axis. In the raw images the epipolar lines therefore run
roughly along the raw y axis, which is **horizontal in the rotated (ccw) viewing image**, as on an ordinary
side-by-side rig. Epipolar error is the **vertical** miss in the rotated view.

### Two directions of error

Any error in where an LED appears splits into two parts:

| Direction | What it becomes | Seen by the epipolar check? |
|---|---|---|
| **Along** the epipolar line | a wrong disparity, so a **wrong depth** (~1 cm per px here) | **No.** The point still lies on the line. |
| **Across** the epipolar line | rays that do not meet: **epipolar error** | **Yes** |

So a small epipolar error does **not** prove that depth is right. A focal length that is 2% off, for example, scales
every depth by 2% and leaves the epipolar error at zero.

### Intrinsic vs extrinsic: which one?

In a stereo rig, "calibration" means three different things:

| | What | Symbols | Where it comes from |
|---|---|---|---|
| **Intrinsics**, per camera | focal lengths, principal point, lens distortion | M1 D1, M2 D2 | lens shots / ChArUco (`capture_calibration_lens`, `stereo_calibrate_lens.py`) |
| **Stereo extrinsics** | camera 2's rotation and position relative to camera 1 | R_s, T_s (in the YAML: R, T) | board pairs seen by both cameras, lenses held fixed |
| **Rig-to-world** | which way is down, camera height | the level frame | not from the board: from the robot (`--level robot`) or the mount (`--tilt`) |

**Epipolar error depends on the first two together.** The intrinsics turn each pixel into a ray direction (undistort
with M and D). The stereo extrinsics place camera 2's rays relative to camera 1's (E = [T]×R). An error in either can
push a match off its line. **Rig-to-world never affects it.** Tilting the whole rig changes nothing between the two
cameras.

Roughly, which calibration errors show up where:

| Error | Across the line (epipolar error) | Along the line (depth only) |
|---|---|---|
| Relative rotation about the optical axis, or about the baseline | ✔ | |
| Principal point / focal length mismatch across the baseline | ✔ | |
| Lens distortion wrong in part of the image | ✔ (varies with position) | ✔ |
| Overall focal-length scale, baseline length | | ✔ |
| Toe-in (convergence) angle, principal point along the baseline | | ✔ (a disparity offset) |
| Centroids not marking the same physical point in both cameras | ✔ | ✔ |

The last row is not calibration at all. Epipolar error is a symptom: it shows that the two detections are
inconsistent, not which input is wrong.

### Where we stand (correction)

An earlier explanation said the ~1.5 px reprojection floor was "set by the calibration". The later calibration log
(`config/CALIBRATION.md`, 2026-12-04) makes that doubtful:

| Calibration | Board corners | LED matches |
|---|---|---|
| 2026-11-25 | 0.67 px | 3–4 px |
| 2026-12-04 (new lenses, same rig) | 0.15–0.18 px | **still 2.5–2.7 px** |

The 2026-12-04 calibration refitted the intrinsics, and the board corners got 4× better. The LED error barely moved.
The cross-check also showed the rig had not moved and the extrinsics came out nearly the same. A calibration that puts
board corners within 0.15 px of their epipolar lines describes the cameras well, at least where the boards were (1.7–4.5
m, across the shared view). The hand-labelled LED centres also showed 2–5 px (`LED_TRIANGULATION_CHECK.md`), so the
detector's centroid method is not the cause either. That leaves the LED itself as the leading suspect: a frosted dome
is a glowing blob a few mm across, not a point, and the two cameras might not mark the same physical spot on it. This
is **not settled**; it is the leading explanation.

Two tests would settle it:

1. **A point target at the LED's position.** Put a ChArUco board (or a printed cross) where the robot's LEDs sit, at
   4.5 m and in the same image region, and measure its corners' epipolar error. About 0.2 px clears the calibration;
   about 2.5 px blames it.
2. **The sign of the LED error.** If every LED misses its line in the same direction by a similar amount, a slight
   relative rotation (extrinsics) is likely. If the direction varies by LED or colour, the LEDs or their centroids are
   the cause.

### How it connects to the two fits

- **Matching:** the epipolar gate (`--epi 6`) decides which red region in camera 1 goes with which red region in
  camera 2. It must be looser than the systematic ~3 px or real LEDs are rejected. The looser gate lets more clutter
  through.
- **Kabsch:** triangulation hides the epipolar error. The closest-approach point quietly splits the miss, and the fit
  never sees it.
- **Reprojection fit:** it cannot hide it. The miss stays as residual pixels, which is why the rms stops at ~1.5 px.
  That makes the reprojection rms a useful health check: if it grows, the detections or the calibration have changed.
