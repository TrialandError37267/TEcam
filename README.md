# TEcam

**TEcam** is a custom FTC computer vision library built by **Trial & Error (FTC Team #37267)** for **FTC BioBuzz**. It wraps `VisionPortal` and `AprilTagProcessor` so teams can detect colored balls, get real-world field distances in inches, track AprilTags, and tune settings live in FTC Dashboard without editing the library code.

* **Website & Browser Tuner:** [https://www.trialanderror37267.com/](https://www.trialanderror37267.com/)
* **Example OpMode:** [`examples/TEcamTestOpMode.java`](examples/TEcamTestOpMode.java)
* **Contact & Suggestions:** `trialanderror37267@gmail.com`

> **Check Back Often for Updates!** TEcam is actively maintained and updated throughout the season for **FTC BioBuzz**—check back frequently for new releases and improvements.

---

## Features

* **Real-World Coordinates Instead of Raw Pixels:** Converts target positions into forward and sideways distances in inches using camera height, pitch, and offsets.
* **Perforated / Holed Ball Support:** Uses OpenCV morphological closing (`Imgproc.MORPH_CLOSE`) plus area and circularity filtering so balls with holes stay grouped cleanly instead of splitting into small false contours.
* **Red Hue Wrap-Around (`0–180` Scale):** Uses OpenCV's `0–180` Hue scale with both low and high red wrap-around bounds (`RED_H_LOW..RED_H_HIGH` and `RED_WRAP_H_LOW..RED_WRAP_H_HIGH`), plus `BLUE` and `YELLOW`.
* **Lighting & Hue Adaptation:** Optional `AUTO_LIGHTING_TUNE` and `AUTO_HUE_SHIFT` adjust brightness and hue windows automatically when venue or arena lighting changes.
* **Built-In `VisionPortal` & AprilTags:** Manages `VisionPortal` (with MJPEG streaming to FTC Dashboard) and optional `AprilTagProcessor` inside `TEcam`.
* **Rotation-Aware Overlay & `@Config` Syncing:** Aligns bounding boxes across `0°`, `90°`, `180°`, and `270°` rotations with upright labels and lets you tune from your OpMode via `syncConfigToTEcam()`.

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
// --- Camera Mount & Shape Settings ---
// CAMERA_HEIGHT_INCHES: How high the camera lens sits above the floor in inches; used to calculate distance from the ground.
// CAMERA_PITCH_DEGREES: Downward tilt angle of the camera in degrees; used to project vertical pixels into floor distance.
// FORWARD_OFFSET_INCHES: Forward or backward offset (in inches) added to the calculated forward distance (fieldX).
// SIDE_OFFSET_INCHES: Left or right offset (in inches) added to the calculated sideways distance (fieldY).
// MIN_CONTOUR_AREA: Minimum pixel area a detected shape must have to count as a target (filters out tiny noise/specks).
// MIN_CIRCULARITY: Roundness filter (0.0 to 1.0, where 1.0 is a circle); filters out stretched or irregular shapes that aren't balls.
// DRAW_BOUNDING_BOXES: Turns colored bounding boxes and labels on or off on the FTC Dashboard / Driver Station canvas.
// FORCE_MJPEG: OpMode flag for MJPEG stream preference when configuring your test OpMode.
// ROTATION_DEGREES: Rotates the camera frame (0, 90, 180, or 270 degrees) to match how your webcam is physically mounted.

// --- Lighting Auto-Tune Settings ---
// AUTO_LIGHTING_TUNE: Automatically adapts brightness (Value) and low-light Saturation bounds as overall frame brightness changes.
// AUTO_HUE_SHIFT: Slightly shifts hue windows based on frame brightness changes so color tracking stays steady across lighting shifts.
// AUTO_CAMERA_CONTROLS: Flag for automatic camera control behavior in your OpMode config.
// LIGHTING_ADAPT_RATE: Smoothing speed (0.01 to 1.0) for how quickly smoothedBrightness reacts to lighting changes; higher is faster, lower is smoother.
// VAL_WINDOW_HALF: Half-width of the brightness (Value) window around the smoothed frame brightness when AUTO_LIGHTING_TUNE is on.
// MAX_HUE_SHIFT: Maximum number of hue steps (0..180 scale) AUTO_HUE_SHIFT is allowed to shift in either direction.

// --- HSV Color Thresholds (OpenCV H: 0..180, S/V: 0..255) ---
// RED_H_LOW / RED_H_HIGH: Low-end OpenCV Hue range for red (typically near 0–12).
// RED_WRAP_H_LOW / RED_WRAP_H_HIGH: High-end OpenCV Hue wrap-around range for red (typically 170–180) because red sits on both ends of OpenCV's hue wheel.
// BLUE_H_LOW / BLUE_H_HIGH: OpenCV Hue range for blue targets (e.g., 90–140).
// YELLOW_H_LOW / YELLOW_H_HIGH: OpenCV Hue range for yellow targets (e.g., 18–38).
// SAT_LOW / SAT_HIGH: Minimum and maximum color saturation (0–255); raising SAT_LOW ignores washed-out or gray/white reflections.
// VAL_LOW / VAL_HIGH: Minimum and maximum brightness/value (0–255); lowering VAL_LOW helps detect balls in darker areas or shadows.

// --- TEcam Outputs & Helpers ---
// tecam.redFieldX, tecam.redFieldY: Forward and sideways distance (in inches) to the primary detected Red ball (-1 if not detected).
// tecam.blueFieldX, tecam.blueFieldY: Forward and sideways distance (in inches) to the primary detected Blue ball (-1 if not detected).
// tecam.yellowFieldX, tecam.yellowFieldY: Forward and sideways distance (in inches) to the primary detected Yellow ball (-1 if not detected).
// tecam.boxedColor / tecam.boxedColors: Currently boxed ball color(s) ("RED", "BLUE", "YELLOW", or "NONE").
// tecam.getAllBalls(): Returns a list of every detected BallDetection (color, fieldX, fieldY, pixelX, pixelY, box).
// tecam.getAprilTagDetections(): Returns active AprilTagDetection results from the built-in AprilTagProcessor.
// tecam.setTargetEnabled("RED", false): Enables or disables tracking for "RED", "BLUE", or "YELLOW".
// tecam.statusMessage: Current status summary string showing detected ball count, boxed color, and AprilTag count.
// tecam.close(): Stops the FTC Dashboard camera stream, closes VisionPortal, and releases OpenCV Mat resources.
