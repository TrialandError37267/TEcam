package org.firstinspires.ftc.tecam;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.opencv.imgproc.Moments;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

@Config
public class TEcam implements VisionProcessor {

    public static class BallDetection {
        public final String color;
        public final double fieldX;
        public final double fieldY;
        public final double pixelX;
        public final double pixelY;
        public final Rect box;

        public BallDetection(String color, double fieldX, double fieldY, double pixelX, double pixelY, Rect box) {
            this.color = color;
            this.fieldX = fieldX;
            this.fieldY = fieldY;
            this.pixelX = pixelX;
            this.pixelY = pixelY;
            this.box = box;
        }
    }

    // --- Camera Mount & Detection Constants (Set from Outside or FTC Dashboard) ---
    public static double CAMERA_HEIGHT_INCHES = 9.0;
    public static double CAMERA_PITCH_DEGREES = 25.0;
    public static double FORWARD_OFFSET_INCHES = 0.0;
    public static double SIDE_OFFSET_INCHES = 0.0;
    public static double MIN_CONTOUR_AREA = 250.0;
    public static double MIN_CIRCULARITY = 0.45;
    public static boolean DRAW_BOUNDING_BOXES = true;
    public static VisionPortal.StreamFormat STREAM_FORMAT = VisionPortal.StreamFormat.MJPEG;

    // --- Lighting Auto-Tune Settings (Set from Outside or FTC Dashboard) ---
    public static boolean AUTO_LIGHTING_TUNE = true;
    public static boolean AUTO_HUE_SHIFT = true;
    public static boolean AUTO_CAMERA_CONTROLS = true;
    public static double LIGHTING_ADAPT_RATE = 0.14;
    public static int VAL_WINDOW_HALF = 80;
    public static int MAX_HUE_SHIFT = 6;

    // --- HSV Color Thresholds (Set from Outside or FTC Dashboard) ---
    public static int RED_H_LOW = 0, RED_H_HIGH = 10;
    public static int RED_WRAP_H_LOW = 170, RED_WRAP_H_HIGH = 180;
    public static int BLUE_H_LOW = 100, BLUE_H_HIGH = 130;
    public static int YELLOW_H_LOW = 20, YELLOW_H_HIGH = 35;
    public static int SAT_LOW = 75, SAT_HIGH = 255;
    public static int VAL_LOW = 55, VAL_HIGH = 255;

    // --- Public Coordinates & Status (Read from Outside) ---
    public double redFieldX = -1, redFieldY = -1;
    public double blueFieldX = -1, blueFieldY = -1;
    public double yellowFieldX = -1, yellowFieldY = -1;
    public double detectedSceneBrightness = -1;
    public int appliedHueShift = 0;
    public String statusMessage = "Initialized";

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private final Set<String> activeColors = new HashSet<>();

    private final Mat hsvMat = new Mat();
    private final Mat maskMain = new Mat();
    private final Mat maskWrap = new Mat();
    private final Mat combinedMask = new Mat();
    private final List<Mat> hsvChannels = new ArrayList<>(3);

    private final Object detectionsLock = new Object();
    private List<BallDetection> latestRedBalls = new ArrayList<>();
    private List<BallDetection> latestBlueBalls = new ArrayList<>();
    private List<BallDetection> latestYellowBalls = new ArrayList<>();
    private List<BallDetection> latestAllBalls = new ArrayList<>();

    private double smoothedBrightness = -1;
    private double smoothedHue = -1;
    private Double baselineHue = null;
    private boolean cameraAutoApplied = false;
    private int frameWidth = 0;
    private int frameHeight = 0;

    public TEcam() {
        activeColors.add("RED");
        activeColors.add("BLUE");
        activeColors.add("YELLOW");
    }

    public TEcam(HardwareMap hardwareMap, String webcamName) {
        this(hardwareMap, webcamName, true);
    }

    public TEcam(HardwareMap hardwareMap, String webcamName, boolean enableAprilTags) {
        this();
        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, webcamName));

        if (STREAM_FORMAT != null) {
            builder.setStreamFormat(STREAM_FORMAT);
        }

        if (enableAprilTags) {
            aprilTagProcessor = new AprilTagProcessor.Builder().build();
            builder.addProcessor(aprilTagProcessor);
        }

        visionPortal = builder.addProcessor(this).build();
        FtcDashboard.getInstance().startCameraStream(visionPortal, 0);
    }

    public void resetLightingBaseline() {
        smoothedBrightness = -1;
        smoothedHue = -1;
        baselineHue = null;
        appliedHueShift = 0;
        cameraAutoApplied = false;
    }

    public void setTargetEnabled(String color, boolean enabled) {
        String upper = color.toUpperCase(Locale.ROOT);
        if (enabled) {
            activeColors.add(upper);
        } else {
            activeColors.remove(upper);
        }
    }

    public List<BallDetection> getAllBalls() {
        synchronized (detectionsLock) {
            return new ArrayList<>(latestAllBalls);
        }
    }

    public List<BallDetection> getBallsByColor(String color) {
        String upper = color.toUpperCase(Locale.ROOT);
        synchronized (detectionsLock) {
            if ("RED".equals(upper)) return new ArrayList<>(latestRedBalls);
            if ("BLUE".equals(upper)) return new ArrayList<>(latestBlueBalls);
            if ("YELLOW".equals(upper)) return new ArrayList<>(latestYellowBalls);
            return new ArrayList<>();
        }
    }

    public double[] getTargetPosition(String color) {
        switch (color.toUpperCase(Locale.ROOT)) {
            case "RED":
                return new double[]{redFieldX, redFieldY};
            case "BLUE":
                return new double[]{blueFieldX, blueFieldY};
            case "YELLOW":
                return new double[]{yellowFieldX, yellowFieldY};
            default:
                return new double[]{-1, -1};
        }
    }

    public List<AprilTagDetection> getAprilTagDetections() {
        if (aprilTagProcessor != null) {
            return aprilTagProcessor.getDetections();
        }
        return new ArrayList<>();
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        frameWidth = width;
        frameHeight = height;
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (frame == null || frame.empty()) {
            return frame;
        }

        Imgproc.cvtColor(frame, hsvMat, Imgproc.COLOR_RGB2HSV);
        applyCameraAutoControlsIfNeeded();
        updateLightingAdaptation();

        int effValLow = clamp(VAL_LOW, 0, 255);
        int effValHigh = clamp(VAL_HIGH, effValLow, 255);
        int effSatLow = clamp(SAT_LOW, 0, 255);
        int effSatHigh = clamp(SAT_HIGH, effSatLow, 255);
        int hueShift = 0;

        if (AUTO_LIGHTING_TUNE && smoothedBrightness >= 0) {
            int centerV = (int) Math.round(smoothedBrightness);
            effValLow = clamp(centerV - VAL_WINDOW_HALF, 15, 215);
            effValHigh = clamp(centerV + VAL_WINDOW_HALF, effValLow + 25, 255);

            if (smoothedBrightness < 100) {
                effSatLow = clamp(SAT_LOW - 25, 15, 255);
            }
        }

        if (AUTO_LIGHTING_TUNE && AUTO_HUE_SHIFT && baselineHue != null && smoothedHue >= 0) {
            int maxShift = clamp(MAX_HUE_SHIFT, 0, 20);
            hueShift = clamp((int) Math.round(smoothedHue - baselineHue), -maxShift, maxShift);
        }
        appliedHueShift = hueShift;

        List<BallDetection> redList = activeColors.contains("RED")
                ? findBallsForColor(
                "RED",
                new Scalar(clamp(RED_H_LOW + hueShift, 0, 180), effSatLow, effValLow),
                new Scalar(clamp(RED_H_HIGH + hueShift, 0, 180), effSatHigh, effValHigh),
                new Scalar(clamp(RED_WRAP_H_LOW + hueShift, 0, 180), effSatLow, effValLow),
                new Scalar(clamp(RED_WRAP_H_HIGH + hueShift, 0, 180), effSatHigh, effValHigh)
        )
                : Collections.emptyList();

        List<BallDetection> blueList = activeColors.contains("BLUE")
                ? findBallsForColor(
                "BLUE",
                new Scalar(clamp(BLUE_H_LOW + hueShift, 0, 180), effSatLow, effValLow),
                new Scalar(clamp(BLUE_H_HIGH + hueShift, 0, 180), effSatHigh, effValHigh),
                null,
                null
        )
                : Collections.emptyList();

        List<BallDetection> yellowList = activeColors.contains("YELLOW")
                ? findBallsForColor(
                "YELLOW",
                new Scalar(clamp(YELLOW_H_LOW + hueShift, 0, 180), effSatLow, effValLow),
                new Scalar(clamp(YELLOW_H_HIGH + hueShift, 0, 180), effSatHigh, effValHigh),
                null,
                null
        )
                : Collections.emptyList();

        redFieldX = redList.isEmpty() ? -1 : redList.get(0).fieldX;
        redFieldY = redList.isEmpty() ? -1 : redList.get(0).fieldY;
        blueFieldX = blueList.isEmpty() ? -1 : blueList.get(0).fieldX;
        blueFieldY = blueList.isEmpty() ? -1 : blueList.get(0).fieldY;
        yellowFieldX = yellowList.isEmpty() ? -1 : yellowList.get(0).fieldX;
        yellowFieldY = yellowList.isEmpty() ? -1 : yellowList.get(0).fieldY;

        List<BallDetection> combined = new ArrayList<>(redList.size() + blueList.size() + yellowList.size());
        combined.addAll(redList);
        combined.addAll(blueList);
        combined.addAll(yellowList);

        synchronized (detectionsLock) {
            latestRedBalls = redList;
            latestBlueBalls = blueList;
            latestYellowBalls = yellowList;
            latestAllBalls = combined;
        }

        int tagCount = getAprilTagDetections().size();
        statusMessage = "Balls: " + combined.size()
                + (AUTO_LIGHTING_TUNE ? " | LightAuto(dH:" + appliedHueShift + ")" : " | LightAuto:OFF")
                + (tagCount > 0 ? " | Tags:" + tagCount : "");
        return frame;
    }

    private void applyCameraAutoControlsIfNeeded() {
        if (!AUTO_CAMERA_CONTROLS || cameraAutoApplied || visionPortal == null) {
            return;
        }

        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return;
        }

        try {
            WhiteBalanceControl wb = visionPortal.getCameraControl(WhiteBalanceControl.class);
            if (wb != null) {
                wb.setMode(WhiteBalanceControl.Mode.AUTO);
            }

            ExposureControl exp = visionPortal.getCameraControl(ExposureControl.class);
            if (exp != null && exp.isModeSupported(ExposureControl.Mode.ContinuousAuto)) {
                exp.setMode(ExposureControl.Mode.ContinuousAuto);
            } else if (exp != null && exp.isModeSupported(ExposureControl.Mode.Auto)) {
                exp.setMode(ExposureControl.Mode.Auto);
            }

            cameraAutoApplied = true;
        } catch (Exception ignored) {
        }
    }

    private void updateLightingAdaptation() {
        hsvChannels.clear();
        Core.split(hsvMat, hsvChannels);
        if (hsvChannels.size() >= 3) {
            double meanH = Core.mean(hsvChannels.get(0)).val[0];
            double meanV = Core.mean(hsvChannels.get(2)).val[0];
            detectedSceneBrightness = meanV;

            double alpha = clampDouble(LIGHTING_ADAPT_RATE, 0.01, 1.0);
            smoothedBrightness = (smoothedBrightness < 0)
                    ? meanV
                    : smoothedBrightness + alpha * (meanV - smoothedBrightness);
            smoothedHue = (smoothedHue < 0)
                    ? meanH
                    : smoothedHue + alpha * (meanH - smoothedHue);
            if (baselineHue == null) {
                baselineHue = smoothedHue;
            }

            for (Mat ch : hsvChannels) {
                ch.release();
            }
        }
    }

    private List<BallDetection> findBallsForColor(String colorName, Scalar lower1, Scalar upper1, Scalar lower2, Scalar upper2) {
        Core.inRange(hsvMat, lower1, upper1, maskMain);

        if (lower2 != null && upper2 != null) {
            Core.inRange(hsvMat, lower2, upper2, maskWrap);
            Core.bitwise_or(maskMain, maskWrap, combinedMask);
        } else {
            maskMain.copyTo(combinedMask);
        }

        List<MatOfPoint> contours = new ArrayList<>();
        Mat hierarchy = new Mat();
        Imgproc.findContours(combinedMask, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
        hierarchy.release();

        List<BallDetection> detections = new ArrayList<>();

        for (MatOfPoint contour : contours) {
            double area = Imgproc.contourArea(contour);
            if (area >= MIN_CONTOUR_AREA) {
                MatOfPoint2f contour2f = new MatOfPoint2f(contour.toArray());
                double perimeter = Imgproc.arcLength(contour2f, true);
                double circularity = (perimeter > 0) ? (4.0 * Math.PI * area) / (perimeter * perimeter) : 0.0;
                contour2f.release();

                if (circularity >= MIN_CIRCULARITY) {
                    Moments mu = Imgproc.moments(contour);
                    if (mu.m00 > 0) {
                        double cx = mu.m10 / mu.m00;
                        double cy = mu.m01 / mu.m00;
                        double[] coords = pixelToFieldCoordinates(cx, cy);
                        Rect box = Imgproc.boundingRect(contour);
                        detections.add(new BallDetection(colorName, coords[0], coords[1], cx, cy, box));
                    }
                }
            }
            contour.release();
        }

        detections.sort((a, b) -> Double.compare(Math.hypot(a.fieldX, a.fieldY), Math.hypot(b.fieldX, b.fieldY)));
        return detections;
    }

    private double[] pixelToFieldCoordinates(double pxX, double pxY) {
        if (frameWidth <= 0 || frameHeight <= 0) {
            return new double[]{0, 0};
        }

        double cx = frameWidth / 2.0;
        double cy = frameHeight / 2.0;

        double normalizedX = (pxX - cx) / cx;
        double normalizedY = (cy - pxY) / cy;

        double pitchRad = Math.toRadians(CAMERA_PITCH_DEGREES);
        double forwardDist = CAMERA_HEIGHT_INCHES * Math.tan(pitchRad + (normalizedY * 0.5))
                + FORWARD_OFFSET_INCHES;
        double lateralDist = (normalizedX * forwardDist * 0.5) + SIDE_OFFSET_INCHES;

        return new double[]{forwardDist, lateralDist};
    }

    private static int clamp(int value, int min, int max) {
        return Math.max(min, Math.min(max, value));
    }

    private static double clampDouble(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public void update() {
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasToUser, Object userContext) {
        Paint textPaint = new Paint();
        textPaint.setColor(Color.CYAN);
        textPaint.setTextSize(28f);
        textPaint.setAntiAlias(true);
        canvas.drawText(statusMessage, 24, 42, textPaint);

        if (!DRAW_BOUNDING_BOXES) return;

        List<BallDetection> balls = getAllBalls();
        Paint boxPaint = new Paint();
        boxPaint.setStyle(Paint.Style.STROKE);
        boxPaint.setStrokeWidth(4f);
        boxPaint.setAntiAlias(true);

        Paint labelPaint = new Paint();
        labelPaint.setTextSize(22f);
        labelPaint.setAntiAlias(true);

        for (BallDetection ball : balls) {
            int colorInt;
            switch (ball.color) {
                case "RED":
                    colorInt = Color.RED;
                    break;
                case "BLUE":
                    colorInt = Color.rgb(0, 160, 255);
                    break;
                default:
                    colorInt = Color.YELLOW;
                    break;
            }
            boxPaint.setColor(colorInt);
            labelPaint.setColor(colorInt);

            float left = ball.box.x * scaleBmpPxToCanvasPx;
            float top = ball.box.y * scaleBmpPxToCanvasPx;
            float right = (ball.box.x + ball.box.width) * scaleBmpPxToCanvasPx;
            float bottom = (ball.box.y + ball.box.height) * scaleBmpPxToCanvasPx;

            canvas.drawRect(new RectF(left, top, right, bottom), boxPaint);
            String label = String.format(Locale.US, "%s (%.1f, %.1f)", ball.color, ball.fieldX, ball.fieldY);
            canvas.drawText(label, left, Math.max(24f, top - 8f), labelPaint);
        }
    }

    public void close() {
        FtcDashboard.getInstance().stopCameraStream();
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
        hsvMat.release();
        maskMain.release();
        maskWrap.release();
        combinedMask.release();
    }
}