# TEcam

**TEcam** is an all-in-one FTC computer vision library built by **Trial & Error (FTC Team #37267)** for **FTC BioBuzz**. It wraps `VisionPortal` and `AprilTagProcessor` so teams can track colored balls, get real-world field distances in inches, detect AprilTags, and tune settings live in FTC Dashboard without editing the library itself.

* **Website & Browser Tuner:** [https://www.trialanderror37267.com/](https://www.trialanderror37267.com/)
* **TeleOp Example:** [`TEcamTeleOpExample.java`](https://github.com/TrialandError37267/TEcam/blob/main/TEcamTeleOpExample.java)
* **Autonomous Example:** [`TEcamAutoExample.java`](https://github.com/TrialandError37267/TEcam/blob/main/TEcamAutoExample.java)
* **Contact & Suggestions:** `trialanderror37267@gmail.com`

> **Check Back Often for Updates!** TEcam is actively maintained and updated throughout the season for **FTC BioBuzz**. New features, tuning improvements, and bug fixes are added frequently—check back often for the latest version.

---

## Features

* **Real-World Distance & Field Coordinates (Not Raw Pixels):** Raw `(x, y)` camera pixels change depending on camera angle, resolution, and how close you are to a target. TEcam projects detections into forward and sideways distances in inches using your camera mount settings.
* **Works on Perforated / Holed Balls:** Uses OpenCV morphological closing (`Imgproc.MORPH_CLOSE`) plus contour area and circularity filtering so balls with holes stay grouped cleanly instead of breaking into tiny false boxes.
* **Red Hue Wrap-Around (`0–180` Scale):** Uses OpenCV's `0–180` Hue scale with both low and high red wrap-around bounds (`RED_H_LOW..RED_H_HIGH` and `RED_WRAP_H_LOW..RED_WRAP_H_HIGH`), plus `BLUE` and `YELLOW` targets.
* **Lighting & Hue Adaptation:** Optional `AUTO_LIGHTING_TUNE` and `AUTO_HUE_SHIFT` adjust brightness and hue windows automatically when venue or arena lighting changes.
* **Built-In `VisionPortal` & AprilTags:** Manages `VisionPortal` (with MJPEG streaming to FTC Dashboard) and optional `AprilTagProcessor` inside `TEcam` so your OpMode stays clean.
* **Rotation-Aware Overlay & `@Config` Syncing:** Aligns bounding boxes across `0°`, `90°`, `180°`, and `270°` rotations while keeping color labels upright and lets you tune from your OpMode via `syncConfigToTEcam()`.

---

## How to Use

1. **Add JitPack** to your root `settings.gradle` (or `settings.gradle.kts`) under `dependencyResolutionManagement.repositories`:

```groovy
dependencyResolutionManagement {
    repositoriesMode.set(RepositoriesMode.FAIL_ON_PROJECT_REPOS)
    repositories {
        google()
        mavenCentral()
        maven { url '[https://jitpack.io](https://jitpack.io)' }
    }
}
```

2. **Add `TEcam`** to your `TeamCode` module `build.gradle` (or `build.gradle.kts`):

```groovy
dependencies {
    implementation 'com.github.TrialandError37267:TEcam:v1.0.0'
}
```

3. **Add an Example OpMode:** Copy [`TEcamTeleOpExample.java`](https://github.com/TrialandError37267/TEcam/blob/main/TEcamTeleOpExample.java) or [`TEcamAutoExample.java`](https://github.com/TrialandError37267/TEcam/blob/main/TEcamAutoExample.java) into your `TeamCode` source folder, sync Gradle, and open FTC Dashboard (`192.168.43.1:8080/dash`) to tune live or use the online web tuner on our website.

---

## Every Setting & What It Means

### Camera Mount & Shape Settings
* **`CAMERA_HEIGHT_INCHES`** — Height of the camera lens above the floor in inches; used to calculate distance from the ground.
* **`CAMERA_PITCH_DEGREES`** — Downward tilt angle of the camera in degrees; used to project vertical pixel positions into floor distance.
* **`FORWARD_OFFSET_INCHES`** — Forward or backward offset (in inches) added to the calculated forward distance (`fieldX`).
* **`SIDE_OFFSET_INCHES`** — Left or right offset (in inches) added to the calculated sideways distance (`fieldY`).
* **`MIN_CONTOUR_AREA`** — Minimum pixel area a detected shape must have to count as a target (filters out tiny noise or specks).
* **`MIN_CIRCULARITY`** — Roundness filter (`0.0` to `1.0`, where `1.0` is a perfect circle); filters out stretched or irregular shapes that aren't balls.
* **`DRAW_BOUNDING_BOXES`** — Turns colored bounding boxes and labels on or off on the FTC Dashboard / Driver Station canvas (`true` or `false`).
* **`FORCE_MJPEG`** — OpMode setting flag for MJPEG stream preference in your test OpMode.
* **`ROTATION_DEGREES`** — Rotates the camera frame (`0`, `90`, `180`, or `270` degrees) to match how your webcam is physically mounted.

### Lighting Auto-Tune Settings
* **`AUTO_LIGHTING_TUNE`** — Automatically adapts brightness (`Value`) and low-light `Saturation` bounds as overall frame brightness changes.
* **`AUTO_HUE_SHIFT`** — Slightly shifts hue windows based on frame brightness changes so color tracking stays steady across lighting shifts.
* **`AUTO_CAMERA_CONTROLS`** — OpMode configuration flag for automatic camera control behavior.
* **`LIGHTING_ADAPT_RATE`** — Smoothing speed (`0.01` to `1.0`) for how quickly `smoothedBrightness` reacts to lighting changes; higher is faster, lower is smoother.
* **`VAL_WINDOW_HALF`** — Half-width of the brightness (`Value`) window around the smoothed frame brightness when `AUTO_LIGHTING_TUNE` is enabled.
* **`MAX_HUE_SHIFT`** — Maximum number of hue steps (`0..180` scale) `AUTO_HUE_SHIFT` is allowed to shift in either direction.

### HSV Color Thresholds (`H`: `0–180`, `S`: `0–255`, `V`: `0–255`)
* **`RED_H_LOW` / `RED_H_HIGH`** — Low-end OpenCV Hue range for red (typically near `0–12`).
* **`RED_WRAP_H_LOW` / `RED_WRAP_H_HIGH`** — High-end OpenCV Hue wrap-around range for red (typically `170–180`) because red sits on both ends of OpenCV's hue wheel.
* **`BLUE_H_LOW` / `BLUE_H_HIGH`** — OpenCV Hue range for blue targets (e.g., `90–140`).
* **`YELLOW_H_LOW` / `YELLOW_H_HIGH`** — OpenCV Hue range for yellow targets (e.g., `18–38`).
* **`SAT_LOW` / `SAT_HIGH`** — Minimum and maximum color saturation (`0–255`); raising `SAT_LOW` ignores washed-out or gray/white reflections.
* **`VAL_LOW` / `VAL_HIGH`** — Minimum and maximum brightness/value (`0–255`); lowering `VAL_LOW` helps detect balls in darker areas or shadows.

---

## Reading Outputs & Helpers from `TEcam`

* **`tecam.redFieldX`, `tecam.redFieldY`** — Forward and sideways distance (in inches) to the primary detected Red ball (`-1` if not detected).
* **`tecam.blueFieldX`, `tecam.blueFieldY`** — Forward and sideways distance (in inches) to the primary detected Blue ball (`-1` if not detected).
* **`tecam.yellowFieldX`, `tecam.yellowFieldY`** — Forward and sideways distance (in inches) to the primary detected Yellow ball (`-1` if not detected).
* **`tecam.boxedColor`** — Primary boxed ball color string (`"RED"`, `"BLUE"`, `"YELLOW"`, or `"NONE"`).
* **`tecam.boxedColors`** — List of all ball colors currently boxed in the frame.
* **`tecam.getAllBalls()`** — Returns a list of every detected `BallDetection` (`color`, `fieldX`, `fieldY`, `pixelX`, `pixelY`, `box`).
* **`tecam.getAprilTagDetections()`** — Returns active `AprilTagDetection` results from the built-in `AprilTagProcessor`.
* **`tecam.setTargetEnabled("RED", false)`** — Enables or disables tracking for `"RED"`, `"BLUE"`, or `"YELLOW"`.
* **`tecam.statusMessage`** — Current status summary string showing detected ball count, boxed color, and AprilTag count.
* **`tecam.close()`** — Stops the FTC Dashboard camera stream, closes `VisionPortal`, and releases OpenCV `Mat` resources.

---

## Updates & Feedback

TEcam is built primarily for **FTC BioBuzz** and receives frequent updates during the season—**check back often for new releases and improvements**. For questions, suggestions, or non-BioBuzz requests, email **`trialanderror37267@gmail.com`**.
