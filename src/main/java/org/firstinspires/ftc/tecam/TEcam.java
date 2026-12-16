package org.firstinspires.ftc.tecam;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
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
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.opencv.imgproc.Moments;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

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

    // --- Configurable Constants (Synced from OpMode / Tuner) ---
    public static double CAMERA_HEIGHT_INCHES = 9.5;
    public static double CAMERA_PITCH_DEGREES = 25.0;
    public static double FORWARD_OFFSET_INCHES = 0.0;
    public static double SIDE_OFFSET_INCHES = 0.0;
    public static double MIN_CONTOUR_AREA = 80.0;
    public static double MIN_CIRCULARITY = 0.45;
    public static boolean DRAW_BOUNDING_BOXES = true;
    public static double BALL_CLUSTER_RADIUS_INCHES = 12.0;
    public static int ROTATION_DEGREES = 0;

    public static boolean AUTO_LIGHTING_TUNE = false;
    public static boolean AUTO_HUE_SHIFT = true;
    public static boolean AUTO_CAMERA_CONTROLS = true;
    public static double LIGHTING_ADAPT_RATE = 0.14;
    public static int VAL_WINDOW_HALF = 80;
    public static int MAX_HUE_SHIFT = 6;

    public static int RED_H_LOW = 0, RED_H_HIGH = 12;
    public static int RED_WRAP_H_LOW = 170, RED_WRAP_H_HIGH = 180;
    public static int BLUE_H_LOW = 90, BLUE_H_HIGH = 140;
    public static int YELLOW_H_LOW = 18, YELLOW_H_HIGH = 38;
    public static int SAT_LOW = 95, SAT_HIGH = 255;
    public static int VAL_LOW = 85, VAL_HIGH = 255;

    // --- Public Outputs ---
    public double redFieldX = -1, redFieldY = -1;
    public double blueFieldX = -1, blueFieldY = -1;
    public double yellowFieldX = -1, yellowFieldY = -1;
    public String boxedColor = "NONE";
    public final List<String> boxedColors = new ArrayList<>();
    public String statusMessage = "Initialized";

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private final Set<String> activeColors = new HashSet<>();

    private final Mat hsvMat = new Mat();
    private final Mat maskMat = new Mat();
    private final Mat wrapMaskMat = new Mat();
    private final Mat closeKernel = Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE, new Size(5, 5));

    private int frameWidth = 0;
    private int frameHeight = 0;
    private boolean brightnessInitialized = false;
    private double smoothedBrightness = 128.0;

    private final Object detectionsLock = new Object();
    private List<BallDetection> latestRedBalls = new ArrayList<>();
    private List<BallDetection> latestBlueBalls = new ArrayList<>();
    private List<BallDetection> latestYellowBalls = new ArrayList<>();
    private List<BallDetection> latestAllBalls = new ArrayList<>();

    public TEcam(HardwareMap hardwareMap, String webcamName) {
        this(hardwareMap, webcamName, true);
    }

    public TEcam(HardwareMap hardwareMap, String webcamName, boolean enableAprilTags) {
        activeColors.add("RED");
        activeColors.add("BLUE");
        activeColors.add("YELLOW");

        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, webcamName))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG);

        if (enableAprilTags) {
            aprilTagProcessor = new AprilTagProcessor.Builder().build();
            builder.addProcessor(aprilTagProcessor);
        }

        visionPortal = builder
                .addProcessor(this)
                .build();

        FtcDashboard.getInstance().startCameraStream(visionPortal, 0);
    }

    public void setTargetEnabled(String color, boolean enabled) {
        String upper = color.toUpperCase();
        if (enabled) {
            activeColors.add(upper);
        } else {
            activeColors.remove(upper);
        }
    }

    public List<AprilTagDetection> getAprilTagDetections() {
        if (aprilTagProcessor != null) {
            return aprilTagProcessor.getDetections();
        }
        return new ArrayList<>();
    }

    public List<BallDetection> getAllBalls() {
        synchronized (detectionsLock) {
            return new ArrayList<>(latestAllBalls);
        }
    }

    public List<BallDetection> getBallsByColor(String color) {
        String upper = color.toUpperCase();
        synchronized (detectionsLock) {
            if ("RED".equals(upper)) return new ArrayList<>(latestRedBalls);
            if ("BLUE".equals(upper)) return new ArrayList<>(latestBlueBalls);
            if ("YELLOW".equals(upper)) return new ArrayList<>(latestYellowBalls);
            return new ArrayList<>();
        }
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        frameWidth = width;
        frameHeight = height;
    }

    private void applyRotation(Mat frame) {
        int normalized = ((ROTATION_DEGREES % 360) + 360) % 360;
        if (normalized == 90) {
            Core.rotate(frame, frame, Core.ROTATE_90_CLOCKWISE);
        } else if (normalized == 180) {
            Core.rotate(frame, frame, Core.ROTATE_180);
        } else if (normalized == 270) {
            Core.rotate(frame, frame, Core.ROTATE_90_COUNTERCLOCKWISE);
        }
        frameWidth = frame.cols();
        frameHeight = frame.rows();
    }

    private int[] computeEffectiveSatVal() {
        int effSatLow = Math.max(0, Math.min(255, SAT_LOW));
        int effSatHigh = Math.max(effSatLow, Math.min(255, SAT_HIGH));
        int effValLow = Math.max(0, Math.min(255, VAL_LOW));
        int effValHigh = Math.max(effValLow, Math.min(255, VAL_HIGH));

        if (!AUTO_LIGHTING_TUNE) {
            return new int[]{effSatLow, effSatHigh, effValLow, effValHigh};
        }

        List<Mat> channels = new ArrayList<>();
        Core.split(hsvMat, channels);
        double meanV = channels.size() >= 3 ? Core.mean(channels.get(2)).val[0] : smoothedBrightness;
        for (Mat ch : channels) {
            ch.release();
        }

        if (!brightnessInitialized) {
            smoothedBrightness = meanV;
            brightnessInitialized = true;
        } else {
            double rate = Math.max(0.01, Math.min(1.0, LIGHTING_ADAPT_RATE));
            smoothedBrightness = (1.0 - rate) * smoothedBrightness + rate * meanV;
        }

        int winLow = (int) Math.round(smoothedBrightness - VAL_WINDOW_HALF);
        int winHigh = (int) Math.round(smoothedBrightness + VAL_WINDOW_HALF);
        effValLow = Math.max(0, Math.min(effValHigh, Math.min(effValLow, winLow)));
        effValHigh = Math.min(255, Math.max(effValLow, Math.max(effValHigh, winHigh)));

        if (smoothedBrightness < 85.0) {
            effSatLow = Math.max(20, effSatLow - 15);
        }

        return new int[]{effSatLow, effSatHigh, effValLow, effValHigh};
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        applyRotation(frame);
        Imgproc.cvtColor(frame, hsvMat, Imgproc.COLOR_RGB2HSV);

        int[] sv = computeEffectiveSatVal();
        int effSatLow = sv[0];
        int effSatHigh = sv[1];
        int effValLow = sv[2];
        int effValHigh = sv[3];

        int hueShift = 0;
        if (AUTO_HUE_SHIFT) {
            double deltaBright = smoothedBrightness - 128.0;
            hueShift = (int) Math.round((deltaBright / 128.0) * MAX_HUE_SHIFT);
            hueShift = Math.max(-MAX_HUE_SHIFT, Math.min(MAX_HUE_SHIFT, hueShift));
        }

        List<BallDetection> redList = activeColors.contains("RED")
                ? detectBallsForColor(
                "RED",
                Math.max(0, Math.min(180, RED_H_LOW + hueShift)),
                Math.max(0, Math.min(180, RED_H_HIGH + hueShift)),
                Math.max(0, Math.min(180, RED_WRAP_H_LOW + hueShift)),
                Math.max(0, Math.min(180, RED_WRAP_H_HIGH + hueShift)),
                effSatLow, effSatHigh, effValLow, effValHigh
        )
                : Collections.emptyList();

        List<BallDetection> blueList = activeColors.contains("BLUE")
                ? detectBallsForColor(
                "BLUE",
                Math.max(0, Math.min(180, BLUE_H_LOW + hueShift)),
                Math.max(0, Math.min(180, BLUE_H_HIGH + hueShift)),
                -1, -1,
                effSatLow, effSatHigh, effValLow, effValHigh
        )
                : Collections.emptyList();

        List<BallDetection> yellowList = activeColors.contains("YELLOW")
                ? detectBallsForColor(
                "YELLOW",
                Math.max(0, Math.min(180, YELLOW_H_LOW + hueShift)),
                Math.max(0, Math.min(180, YELLOW_H_HIGH + hueShift)),
                -1, -1,
                effSatLow, effSatHigh, effValLow, effValHigh
        )
                : Collections.emptyList();

        updatePrimaryColorFields(redList, blueList, yellowList);

        List<BallDetection> combined = new ArrayList<>();
        combined.addAll(redList);
        combined.addAll(blueList);
        combined.addAll(yellowList);

        synchronized (detectionsLock) {
            latestRedBalls = redList;
            latestBlueBalls = blueList;
            latestYellowBalls = yellowList;
            latestAllBalls = combined;

            boxedColors.clear();
            for (BallDetection b : combined) {
                if (!boxedColors.contains(b.color)) {
                    boxedColors.add(b.color);
                }
            }
            boxedColor = boxedColors.isEmpty() ? "NONE" : boxedColors.get(0);
        }

        statusMessage = "TEcam | Balls: " + combined.size()
                + " | Boxed: " + boxedColor
                + " | Tags: " + getAprilTagDetections().size();
        return frame;
    }

    private void updatePrimaryColorFields(List<BallDetection> reds, List<BallDetection> blues, List<BallDetection> yellows) {
        redFieldX = !reds.isEmpty() ? reds.get(0).fieldX : -1;
        redFieldY = !reds.isEmpty() ? reds.get(0).fieldY : -1;

        blueFieldX = !blues.isEmpty() ? blues.get(0).fieldX : -1;
        blueFieldY = !blues.isEmpty() ? blues.get(0).fieldY : -1;

        yellowFieldX = !yellows.isEmpty() ? yellows.get(0).fieldX : -1;
        yellowFieldY = !yellows.isEmpty() ? yellows.get(0).fieldY : -1;
    }

    private List<BallDetection> detectBallsForColor(
            String colorName,
            int hLow,
            int hHigh,
            int wrapHLow,
            int wrapHHigh,
            int sLow,
            int sHigh,
            int vLow,
            int vHigh
    ) {
        Core.inRange(hsvMat, new Scalar(hLow, sLow, vLow), new Scalar(hHigh, sHigh, vHigh), maskMat);
        if (wrapHLow >= 0 && wrapHHigh >= wrapHLow) {
            Core.inRange(hsvMat, new Scalar(wrapHLow, sLow, vLow), new Scalar(wrapHHigh, sHigh, vHigh), wrapMaskMat);
            Core.bitwise_or(maskMat, wrapMaskMat, maskMat);
        }

        // Bridges small holes/cutouts in balls so they do not fragment into tiny contours
        Imgproc.morphologyEx(maskMat, maskMat, Imgproc.MORPH_CLOSE, closeKernel);

        List<MatOfPoint> contours = new ArrayList<>();
        Mat hierarchy = new Mat();
        Imgproc.findContours(maskMat, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

        List<BallDetection> results = new ArrayList<>();

        for (MatOfPoint contour : contours) {
            double area = Imgproc.contourArea(contour);
            if (area < MIN_CONTOUR_AREA) {
                continue;
            }

            MatOfPoint2f contour2f = new MatOfPoint2f(contour.toArray());
            double perimeter = Imgproc.arcLength(contour2f, true);
            double circularity = (perimeter > 0) ? (4.0 * Math.PI * area) / (perimeter * perimeter) : 0.0;
            contour2f.release();

            if (circularity < MIN_CIRCULARITY) {
                continue;
            }

            Moments mu = Imgproc.moments(contour);
            if (mu.m00 > 0) {
                double cx = mu.m10 / mu.m00;
                double cy = mu.m01 / mu.m00;
                double[] coords = pixelToFieldCoordinates(cx, cy);
                Rect box = Imgproc.boundingRect(contour);
                results.add(new BallDetection(colorName, coords[0], coords[1], cx, cy, box));
            }
        }

        hierarchy.release();
        return results;
    }

    private double[] pixelToFieldCoordinates(double pxX, double pxY) {
        if (frameWidth == 0 || frameHeight == 0) return new double[]{0, 0};

        double cx = frameWidth / 2.0;
        double cy = frameHeight / 2.0;

        double normalizedX = (pxX - cx) / cx;
        double normalizedY = (cy - pxY) / cy;

        double pitchRad = Math.toRadians(CAMERA_PITCH_DEGREES);
        double forwardDist = CAMERA_HEIGHT_INCHES * Math.tan(pitchRad + (normalizedY * 0.5)) + FORWARD_OFFSET_INCHES;
        double lateralDist = (normalizedX * forwardDist * 0.5) + SIDE_OFFSET_INCHES;

        return new double[]{forwardDist, lateralDist};
    }

    private int androidColorFor(String colorName) {
        if ("RED".equalsIgnoreCase(colorName)) return Color.RED;
        if ("BLUE".equalsIgnoreCase(colorName)) return Color.CYAN;
        if ("YELLOW".equalsIgnoreCase(colorName)) return Color.YELLOW;
        return Color.WHITE;
    }

    @Override
    public void onDrawFrame(
            Canvas canvas,
            int onscreenWidth,
            int onscreenHeight,
            float scaleBmpPxToCanvasPx,
            float scaleCanvasToDeviceCtx,
            Object userContext
    ) {
        List<BallDetection> ballsSnapshot = getAllBalls();
        List<String> activeBoxed = new ArrayList<>();

        int normalizedRot = ((ROTATION_DEGREES % 360) + 360) % 360;

        if (DRAW_BOUNDING_BOXES) {
            for (BallDetection ball : ballsSnapshot) {
                if (ball.box == null) continue;

                float left = ball.box.x * scaleBmpPxToCanvasPx;
                float top = ball.box.y * scaleBmpPxToCanvasPx;
                float right = (ball.box.x + ball.box.width) * scaleBmpPxToCanvasPx;
                float bottom = (ball.box.y + ball.box.height) * scaleBmpPxToCanvasPx;

                int c = androidColorFor(ball.color);

                canvas.save();
                if (normalizedRot == 90) {
                    canvas.translate(onscreenWidth, 0f);
                    canvas.rotate(90f);
                } else if (normalizedRot == 180) {
                    canvas.translate(onscreenWidth, onscreenHeight);
                    canvas.rotate(180f);
                } else if (normalizedRot == 270) {
                    canvas.translate(0f, onscreenHeight);
                    canvas.rotate(270f);
                }

                Paint boxPaint = new Paint();
                boxPaint.setColor(c);
                boxPaint.setStyle(Paint.Style.STROKE);
                boxPaint.setStrokeWidth(4f);
                canvas.drawRect(left, top, right, bottom, boxPaint);
                canvas.restore();

                // Draw label upright in screen coordinates so rotation never flips or tilts text
                Paint labelPaint = new Paint();
                labelPaint.setColor(c);
                labelPaint.setStyle(Paint.Style.FILL);
                labelPaint.setTextSize(32f);

                float labelX = Math.max(16f, Math.min(left, onscreenWidth - 260f));
                float labelY = Math.max(78f, top - 8f);
                canvas.drawText(
                        String.format("%s (%.0f, %.0f)", ball.color, ball.fieldX, ball.fieldY),
                        labelX,
                        labelY,
                        labelPaint
                );

                if (!activeBoxed.contains(ball.color)) {
                    activeBoxed.add(ball.color);
                }
            }
        }

        for (BallDetection ball : ballsSnapshot) {
            if (!activeBoxed.contains(ball.color)) {
                activeBoxed.add(ball.color);
            }
        }

        Paint hudPaint = new Paint();
        hudPaint.setColor(Color.CYAN);
        hudPaint.setStyle(Paint.Style.FILL);
        hudPaint.setTextSize(34f);

        String summary = activeBoxed.isEmpty() ? "NONE" : String.join(", ", activeBoxed);
        canvas.drawText("TEcam | Rot: " + normalizedRot + "° | Boxed: " + summary, 24f, 44f, hudPaint);
    }

    public void close() {
        FtcDashboard.getInstance().stopCameraStream();
        if (visionPortal != null) {
            visionPortal.close();
        }
        hsvMat.release();
        maskMat.release();
        wrapMaskMat.release();
        closeKernel.release();
    }
}