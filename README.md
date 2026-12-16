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
