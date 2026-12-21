# Diffused LED stereo recordings: detection, centroids and depth

Session of 2026-11-13. It follows on from `LED_DETECTOR_NOTES.md`, which covers the first single-camera tests with bare LEDs and the ring-first colour detector in `leds.py`. This round:

1. Diffused the LEDs and recorded them in stereo at six current settings and two exposures.
2. Labelled the true LED centres by hand.
3. Checked clipping, colour thresholds and the closing step.
4. Added a bright-core centroid.
5. Triangulated the LEDs in 3D.

## Recordings

Twelve stereo clips are in `C:\Users\justi\479_led_recordings\`. The index file `diffused_recordings_2026-11-13.txt` there lists them all.

| Shared setup | Value |
|---|---|
| Scene | Same for all clips; nothing moved between them |
| Distance | About 4.68 m, measured on the floor, perpendicular from the cameras' midpoint (about 2–3 cm behind the lenses) to the line through the LEDs |
| LED spacing | 36 cm, side by side, red on the left |
| Diffusion | Frosted tape |
| Cameras | Hardware-triggered stereo pair: primary 25376120 (left, calibration M1), secondary 25376121 (right, M2) |
| Capture | 70 fps, 5 s = 350 pairs, 1920×1200 BayerRG8, white balance red 1.28 / blue 2.08, gamma off |
| Recorder | `build\Release\preview.exe <config> <folder> 5 --stereo`, with a copy of `config/` changed only in fps, exposure and gain. The repo's `config/camera.yaml` was not changed. |
| Per folder | `primary.raw`, `secondary.raw`, `timestamps.csv`, `metadata.txt`, plus `camera_used.yaml` (exact settings) and `notes.txt` |

Each LED setup was recorded at both camera settings: **8330 µs / 6 dB** and **4000 µs / 12.3 dB**. Those give about the same brightness (8.33 × 2.0 ≈ 4 × 4.1).

| Supply | Resistor | Folder suffix | Estimated red current | Estimated blue current |
|---|---|---|---|---|
| 5 V | 45 Ω | `_45ohm` | about 65 mA | about 40 mA |
| 5 V | 65 Ω | `_65ohm` | about 46 mA | about 29 mA |
| 5 V | 153 Ω | `_153ohm` | about 20 mA | about 12 mA |
| 3.3 V | 45 Ω | `_45ohm_3v3` | about 29 mA | about 4 mA |
| 3.3 V | 65 Ω | `_65ohm_3v3` | about 20 mA | about 3 mA |
| 3.3 V | 153 Ω | `_153ohm_3v3` | about 8.5 mA | about 1–2 mA |

Currents are estimates, not measurements: one series resistor per LED, with typical forward voltages of red about 2.0 V and blue about 3.1 V. Blue at 3.3 V is very uncertain, because its forward voltage is close to the supply.

Folder names follow `stereo_diffused_70fps_exp<µs>_gain<dB><suffix>`.

All 12 clips have 350 of 350 pairs, with nothing missing. The 4000 µs, 3.3 V, 153 Ω clip is a retake: two earlier tries lost 22 and then 65 pairs to slow disk writes. That was after about 16 GB of recording in a row; the disk recovered after a pause.

## Hand labels

`led_label.py <folder>` steps through frame 0 of every recording and camera (24 views). It has a zoom that follows the cursor and holds still while the cursor is inside it. Labels go to `<recording>\labels\leds.csv`, with pixel centres on whole numbers.

**Caveat:** all the clicks were made in the full view, which is shown at half size, so every label sits on a 2 px grid. That limits the measurable centroid error to about ±1 px, which is about 0.77 px of average error from the labels alone. Clicking inside the zoom would give sub-pixel labels.

## Pipeline changes

- **`leds.py`**
  - It's importable now; the command-line behaviour is unchanged.
  - `regions(..., close=False)` skips the 3×3 closing.
  - Each region also records `clipped` (fraction of cells with any channel at 250 or more) and `peak` (highest value per channel).
  - Each region gets a **core centroid** (`x_core`, `y_core`, `core_used`); see below.
- **`leds_stereo.py`:** for each recording and both cameras:
  - searches colour thresholds
  - applies the 36 cm spacing filter
  - measures frames found, centroid errors and clipping, with and without the closing
  - measures the red–blue distance in pixels and cm

  `--reuse-thresholds` skips the search, which takes about 12 minutes; a full run takes about 17 minutes with 4 jobs.
- **`leds_depth.py`:** triangulates the LEDs in 3D (see Depth).
- **Spacing filter:** a red and a blue region whose centroids are within ±15% of the expected spacing and roughly side by side (vertical offset under 25% of it). If several pairs pass, the one closest to the expected spacing wins. The expected spacing is fx × 0.36 m ÷ 4.68 m: **178.6 px** for the primary camera (fx 2321) and **181.6 px** for the secondary (fx 2361). This uses the known distance; it isn't a depth measurement.
- An LED counts as **found** when the chosen pair's region of its colour is within 8 px of its label.

### Core centroid (`leds.core_centroid`)

Colour finds and names each LED; the clipped core gives its position, but only when the core is attached to the colour region.

1. **Brightness:** each cell's R + G + B, in a window reaching 8 cells beyond the colour region.
2. **Threshold:** 50% of the brightest cell **within 2 cells of the region**. A brighter light further away can't raise it.
3. **Candidate blobs:** connected groups of cells above the threshold that come within 2 cells of the region and are no bigger than an LED (40 cells, the size check's maximum).
4. **Choice:** the candidate with the most total brightness. Its brightness-weighted centroid is the LED's position.
5. **Fallback:** if no blob qualifies, the colour region's own weighted centroid is kept (`core_used = 0`). In these 12 clips every detected LED had an attached core (`core_used` = 100%).

## Results

### Clipping: every LED clips in every recording

Around each labelled centre, 5–13 cells have the LED's own channel at 255, at both exposures and every supply and resistor.
- **Red** always has a fully white core (255/255/255).
- **Blue** has a white core at 5 V. At 3.3 V with 65 or 153 Ω its core is cyan instead (G and B clipped, R not).
- Even the lowest current (3.3 V, 153 Ω) clips. Frosted tape barely spreads the light: each LED is still about 3×3 cells (6×6 px) at 4.68 m.

### Best colour thresholds per recording

Searched on every 5th frame of both cameras. Kept: combinations where the spacing filter picks the right pair in every searched frame. Chosen: the fewest false regions per frame.

| Recording | Right pair | Red r ≥, b ≤ | False red / frame | Blue b ≥, r ≤ | False blue / frame |
|---|---|---|---|---|---|
| 4000 µs, 153 Ω | 100% | 0.55, 0.15 | 107 | 0.65, 0.20 | 0.0 |
| 4000 µs, 153 Ω, 3.3 V | 100% | 0.50, 0.15 | 147 | 0.45, 0.15 | 0.7 |
| 4000 µs, 45 Ω | 44% | 0.65, 0.15 | 22 | 0.60, 0.10* | 0.9 |
| 4000 µs, 45 Ω, 3.3 V | 98% | 0.65, 0.15 | 21 | 0.55, 0.25* | 0.0 |
| 4000 µs, 65 Ω | 59% | 0.60, 0.15 | 46 | 0.35, 0.10* | 0.2 |
| 4000 µs, 65 Ω, 3.3 V | 93% | 0.60, 0.15 | 44 | 0.40, 0.20 | 2.5 |
| 8330 µs, 153 Ω | 100% | 0.65, 0.15 | 22 | 0.35, 0.10* | 0.0 |
| 8330 µs, 153 Ω, 3.3 V | 100% | 0.55, 0.20* | 105 | 0.50, 0.15 | 0.0 |
| 8330 µs, 45 Ω | 49% | 0.65, 0.10 | 19 | 0.60, 0.10* | 1.0 |
| 8330 µs, 45 Ω, 3.3 V | 100% | 0.65, 0.15 | 20 | 0.55, 0.15 | 0.0 |
| 8330 µs, 65 Ω | 71% | 0.60, 0.15 | 44 | 0.35, 0.10* | 0.2 |
| 8330 µs, 65 Ω, 3.3 V | 98% | 0.65, 0.15 | 20 | 0.50, 0.15 | 0.0 |

\* At the edge of the searched range: red r from 0.45 to 0.80 and b from 0.05 to 0.20; blue b from 0.35 to 0.70 and r from 0.10 to 0.25.

- **Red** settles at about r ≥ 0.60–0.65, b ≤ 0.15, but still passes 20–150 regions per frame in this warm-lit lab.
- **Blue** varies by recording but is very selective: 0–2.5 false regions per frame.
- **The highest currents (45 and 65 Ω at 5 V) are worst:** the right pair was found in only 44–71% of frames. The bigger glow merges with reflections and washes out the colour.

### Frames found and core centroid error

Out of 350 frames, closing on. Each cell is "frames found, core centroid error in px".

| Recording | Primary red | Primary blue | Secondary red | Secondary blue |
|---|---|---|---|---|
| 4000 µs, 153 Ω | 342, 0.76 | 349, 0.85 | 348, 0.21 | 344, 0.40 |
| 4000 µs, 153 Ω, 3.3 V | 350, 1.38 | 350, 0.92 | 349, 0.40 | 350, 0.35 |
| 4000 µs, 45 Ω | 322, 0.07 | 266, 0.71 | 147, 1.40 | 230, 1.42 |
| 4000 µs, 45 Ω, 3.3 V | 346, 0.77 | 350, 0.61 | 334, 0.78 | 350, 0.88 |
| 4000 µs, 65 Ω | 318, 0.55 | 339, 0.20 | 142, 1.20 | 245, 0.92 |
| 4000 µs, 65 Ω, 3.3 V | 332, 1.02 | 349, 0.57 | 298, 0.91 | 341, 0.90 |
| 8330 µs, 153 Ω | 343, 1.32 | 350, 0.85 | 349, 0.20 | 349, 0.40 |
| 8330 µs, 153 Ω, 3.3 V | 350, 1.31 | 350, 0.97 | 346, 0.13 | 350, 0.46 |
| 8330 µs, 45 Ω | 303, 0.06 | 281, 0.74 | 199, 1.27 | 212, 1.28 |
| 8330 µs, 45 Ω, 3.3 V | 341, 0.78 | 350, 0.61 | 346, 0.78 | 350, 0.88 |
| 8330 µs, 65 Ω | 340, 0.54 | 350, 0.19 | 224, 1.06 | 228, 1.08 |
| 8330 µs, 65 Ω, 3.3 V | 346, 1.06 | 350, 0.47 | 344, 1.04 | 350, 0.89 |

**Overall** (mean error against the labels, weighted by frames found):

| Centroid | Red | Blue |
|---|---|---|
| **Core** | **0.76 px** | **0.70 px** |
| Colour region, brightness-weighted | 3.61 px | 2.16 px |
| Colour region, unweighted | 4.44 px | 2.38 px |

- The core centroid's frame-to-frame jitter averages 0.04 px (red) and 0.02 px (blue).
- Most core errors are at the 2 px label grid's limit, so the true error may be lower.

### Is the closing step needed?

- **For finding the LEDs: yes.** Without it, the red ring often breaks into pieces under the 3-cell minimum, so the pair isn't found. Red was found in 89% of frames with closing against 59% without; blue in 92% against 83%.
- **For colour-region centroids, it hurts red accuracy.** Average error rises by about 0.6 px (1.3 px unweighted), because the closing joins the LED to a red reflection strip about 2 cells below it on the table. For blue it makes no difference.
- **With the core centroid, the closing doesn't affect accuracy:** errors with and without match to within 0.01 px.
- **Why the colour-region centroids are 2–4 px off:** on these small LEDs the coloured ring doesn't go all the way round the white core, so the filled region sits beside the core rather than around it.

### What colour does

| Candidates per frame (10 frames each, two 8330 µs clips) | Count |
|---|---|
| Clipped blobs of LED size, no colour test | 3–5 |
| Red regions | 19–27 |
| Blue regions | 1–2 |

- **Colour is the only cue that tells red from blue.** Both cores clip to near-white.
- **The blue test is strongly selective,** because the scene has little blue.
- **The red test is weak in this lab:** it passes more candidates than "clipped and LED-sized" does, because of the warm lighting, red and orange equipment, and the red LED's reflection on the table. The spacing filter does most of the work for red.

Blue does better because of the scene, not because it clips less. Both clip. Blue's clipped cells also stay cyan (R low) more often, especially at 3.3 V, so more of the blue LED keeps passing its colour test.

### Distance between the LEDs in the image

Core centroids, frames with the right pair, converted to cm assuming the pair faces the camera at 4.68 m:

| | Mean | Range across recordings |
|---|---|---|
| Primary | 179.9 px / 36.26 cm | 179.4–180.2 px, 36.17–36.34 cm |
| Secondary | 182.2 px / 36.10 cm | 181.9–182.6 px, 36.05–36.19 cm |
| Both cameras | 36.19 cm | |

The frame-to-frame variation is under 0.13 px. The primary camera's spacing implies a distance of 2321 × 0.36 ÷ 179.9 = **4.645 m**, consistent with the tape after its 2–3 cm offset.

## Depth (`leds_depth.py`)

**Steps:**
1. Each camera's core centroids are undistorted and rectified with `config/calibration.yaml` (via `flight_common.rect`).
2. An LED is triangulated (`flight_common.tri`) only if its rectified rows in the two cameras agree within 2 px.

**Frame:** the rectified pair's, x right, **y down**, z out of the cameras, in metres, with the origin moved to the **midpoint between the optical centres** (x − B/2). Depth is z.

**Calibration:** baseline 0.5043 m, rectified focal length 2422 px. At 4.68 m the disparity is about 261 px, and each 1 px of disparity error is about 1.8 cm of depth. The labels' rectified rows agree within the 2 px label grid, so the cameras haven't shifted vertically.

**Results:**
- **Clean recordings:** z = 4.516–4.531 m, varying 0.03–1.4 mm frame to frame. The red–blue 3D distance is 34.90–35.05 cm, varying under 0.15 mm. The perpendicular distance from the origin to the LED line, in the floor plane, is 4.519–4.528 m.
- **5 V 45 and 65 Ω:** the row check rejected 100–200 frames per LED where a camera picked the wrong pair. The 5–31 wrong ones it let through raise the depth spread to 2–12 mm in the 45 Ω clips.
- **Position:** the LEDs are about 0.33 m below the cameras' axis (y = +0.33), at x ≈ −0.15 m (red) and +0.20 m (blue).

**Everything is about 2.9% short, and two independent references agree:**
- the 3D LED distance is 34.96 cm against the rig's 36 cm
- the distance is about 4.52 m against about 4.655 m from the tape

Detection isn't the cause: the hand labels triangulate to the same depth. Scaling by 36 ÷ 34.96 = 1.030 gives about 4.66 m, matching the tape. So the stereo calibration is off, in one of two ways:

1. **A scale error,** such as a baseline about 3% short (for example, a board square size entered wrong). It would be the same percentage at every distance.
2. **A small rotation of one camera since the 2026-10-02 calibration:** about 0.18° left–right, adding about 7.8 px to every disparity. The row check can't see it. The error would grow with z².

At one distance the two are indistinguishable. The 36 cm spacing can calibrate the depth either way:
- **Scale:** Z × 0.36 ÷ measured distance (1.030 here).
- **Disparity offset:** solve f·B ÷ (d − Δd) so the LEDs come out 36 cm apart (Δd ≈ 7.8 px here).

The two only disagree at other distances. For example, at a true 8 m, if the cause is an offset, a scale correction would read 7.85 m and an offset correction 8.00 m. Fitting both over many frames at different distances, such as from the robot moving around the court, would separate them. Estimate the correction once from many frames; don't rescale each frame by its own measured spacing.

## Hardware notes

- **Current:**
  - 45 Ω at 5 V (about 65 mA red) is likely above typical 5 mm LED ratings (about 20 mA continuous, 30 mA maximum).
  - For about 20 mA: about 150 Ω for red, about 100 Ω for blue.
  - For blue at 10 mA: about 190 Ω (180–220 Ω).
  - With one resistor value, red always runs at about 1.6× blue's current.
  - Every setting still clipped, so lower current helps mainly by shrinking the glow and its reflections.
- **Ping-pong balls (40 mm):**
  - About 20 px across at 4.68 m against about 6 px now, a much lower peak, and even in all directions.
  - **White** balls also scatter room light, pulling the colour towards white, which hurts a colour-first detector unless the LED is much brighter than the room light.
  - **Translucent coloured diffusers** (orange or red for red, blue for blue) keep the colour saturated.
  - Centre the LED inside the ball to avoid a hot spot.
  - Re-measure the size limits: a ball at 4.68 m is about 80 cells, over the current 40-cell maximum.
- **Exposure** is held at 8.33 ms (mains-light flicker). Gain can go from 6 to 0 dB, halving the signal, if more darkening is needed.

## To do

1. Collect more data with different diffusion (including ping-pong balls, white and coloured) and at several depths (for example 2 m, 4.7 m, 8 m, tape-measured). Rerun `leds_stereo.py` and `leds_depth.py`, and re-measure the size limits.
2. Resolve the 2.9% depth error.
   - Recalibrate: is `data/calibration_images_2026-10-14/` an unprocessed newer calibration set?
   - And/or use the 36 cm spacing at several depths to fit scale against disparity offset, then add an optional correction to `leds_depth.py`.
3. When labelling again, click inside the zoom for sub-pixel labels.
4. Not built yet: tracking between frames, and porting the detector to C++.

## Files

All uncommitted.

| File | What |
|---|---|
| `analysis/led_label.py` | Hand labels of LED centres, frame 0, both cameras |
| `analysis/leds_stereo.py` | Threshold search, spacing filter, frames found, centroid errors, clipping, LED distance |
| `analysis/leds_depth.py` | Triangulation, depth, 3D LED distance, distance to the LED line |
| `analysis/leds.py` | `close` option, clipping fields, `core_centroid` |
| `<recording>\labels\leds.csv` | Hand labels |
| `<recording>\leds_stereo.json`, `leds_depth.json` | Full results per recording |
| `479_led_recordings\leds_stereo_summary.csv`, `leds_depth_summary.csv` | One row per recording, camera and LED |
| `479_led_recordings\diffused_recordings_2026-11-13.txt` | Index of the recordings |

```
python led_label.py C:\Users\justi\479_led_recordings
python leds_stereo.py C:\Users\justi\479_led_recordings --jobs 4 [--reuse-thresholds]
python leds_depth.py C:\Users\justi\479_led_recordings --jobs 4
```
