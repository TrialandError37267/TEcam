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
import org.opencv.imgproc.Imgproc;
import org.opencv.imgproc.Moments;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

public class TEcam implements VisionProcessor {

    // --- Instance Settings (Synced from the OpMode) ---
    public double cameraHeightInches = 9.0;
    public double cameraPitchDegrees = 25.0;

    // Supported values: 0, 90, 180, 270 (clockwise)
    public int rotationDegrees = 0;

    public double minContourArea = 150.0;
    public double minCircularity = 0.45;

    public int redHLow = 0, redHHigh = 12;
    public int redWrapHLow = 170, redWrapHHigh = 180;
    public int blueHLow = 95, blueHHigh = 135;
    public int yellowHLow = 18, yellowHHigh = 38;
    public int satLow = 80, satHigh = 255;
    public int valLow = 50, valHigh = 255;

    // --- Public Outputs ---
    public double redFieldX = -1, redFieldY = -1;
    public double blueFieldX = -1, blueFieldY = -1;
    public double yellowFieldX = -1, yellowFieldY = -1;
    public String statusMessage = "Initialized";

    private static class DetectionResult {
        final double centerX;
        final double centerY;
        final Rect box;

        DetectionResult(double centerX, double centerY, Rect box) {
            this.centerX = centerX;
            this.centerY = centerY;
            this.box = box;
        }
    }

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private Set<String> activeColors = new HashSet<>();

    private Mat hsvMat = new Mat();
    private Mat maskMat = new Mat();
    private Mat wrapMaskMat = new Mat();
    private int frameWidth = 0;
    private int frameHeight = 0;

    public TEcam(HardwareMap hardwareMap, String webcamName) {
        activeColors.add("RED");
        activeColors.add("BLUE");
        activeColors.add("YELLOW");

        aprilTagProcessor = new AprilTagProcessor.Builder().build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, webcamName))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(aprilTagProcessor)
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

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        frameWidth = width;
        frameHeight = height;
    }

    private void applyRotation(Mat frame) {
        int normalized = ((rotationDegrees % 360) + 360) % 360;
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

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        applyRotation(frame);

        Imgproc.cvtColor(frame, hsvMat, Imgproc.COLOR_RGB2HSV);

        redFieldX = -1; redFieldY = -1;
        blueFieldX = -1; blueFieldY = -1;
        yellowFieldX = -1; yellowFieldY = -1;

        if (activeColors.contains("RED")) {
            DetectionResult red = findSphericalObject(
                    new Scalar(redHLow, satLow, valLow),
                    new Scalar(redHHigh, satHigh, valHigh),
                    new Scalar(redWrapHLow, satLow, valLow),
                    new Scalar(redWrapHHigh, satHigh, valHigh)
            );
            if (red != null) {
                double[] coords = pixelToFieldCoordinates(red.centerX, red.centerY);
                redFieldX = coords[0];
                redFieldY = coords[1];
                Imgproc.rectangle(frame, red.box.tl(), red.box.br(), new Scalar(255, 0, 0), 4);
            }
        }

        if (activeColors.contains("BLUE")) {
            DetectionResult blue = findSphericalObject(
                    new Scalar(blueHLow, satLow, valLow),
                    new Scalar(blueHHigh, satHigh, valHigh),
                    null,
                    null
            );
            if (blue != null) {
                double[] coords = pixelToFieldCoordinates(blue.centerX, blue.centerY);
                blueFieldX = coords[0];
                blueFieldY = coords[1];
                Imgproc.rectangle(frame, blue.box.tl(), blue.box.br(), new Scalar(0, 128, 255), 4);
            }
        }

        if (activeColors.contains("YELLOW")) {
            DetectionResult yellow = findSphericalObject(
                    new Scalar(yellowHLow, satLow, valLow),
                    new Scalar(yellowHHigh, satHigh, valHigh),
                    null,
                    null
            );
            if (yellow != null) {
                double[] coords = pixelToFieldCoordinates(yellow.centerX, yellow.centerY);
                yellowFieldX = coords[0];
                yellowFieldY = coords[1];
                Imgproc.rectangle(frame, yellow.box.tl(), yellow.box.br(), new Scalar(255, 255, 0), 4);
            }
        }

        statusMessage = "TEcam Active | Rot: " + rotationDegrees + " | Tags: " + getAprilTagDetections().size();
        return frame;
    }

    private DetectionResult findSphericalObject(Scalar lowerHSV, Scalar upperHSV, Scalar wrapLowerHSV, Scalar wrapUpperHSV) {
        Core.inRange(hsvMat, lowerHSV, upperHSV, maskMat);
        if (wrapLowerHSV != null && wrapUpperHSV != null) {
            Core.inRange(hsvMat, wrapLowerHSV, wrapUpperHSV, wrapMaskMat);
            Core.bitwise_or(maskMat, wrapMaskMat, maskMat);
        }

        List<MatOfPoint> contours = new ArrayList<>();
        Mat hierarchy = new Mat();
        Imgproc.findContours(maskMat, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

        double maxArea = 0;
        Moments bestMoment = null;
        MatOfPoint bestContour = null;

        for (MatOfPoint contour : contours) {
            double area = Imgproc.contourArea(contour);
            if (area < minContourArea) {
                continue;
            }

            MatOfPoint2f contour2f = new MatOfPoint2f(contour.toArray());
            double perimeter = Imgproc.arcLength(contour2f, true);
            double circularity = (perimeter > 0) ? (4.0 * Math.PI * area) / (perimeter * perimeter) : 0.0;
            contour2f.release();

            if (circularity < minCircularity) {
                continue;
            }

            Moments mu = Imgproc.moments(contour);
            if (mu.m00 > 0 && area > maxArea) {
                maxArea = area;
                bestMoment = mu;
                bestContour = contour;
            }
        }

        if (bestMoment != null && bestContour != null) {
            double cx = bestMoment.m10 / bestMoment.m00;
            double cy = bestMoment.m01 / bestMoment.m00;
            Rect boundingBox = Imgproc.boundingRect(bestContour);
            return new DetectionResult(cx, cy, boundingBox);
        }

        return null;
    }

    private double[] pixelToFieldCoordinates(double pxX, double pxY) {
        if (frameWidth == 0 || frameHeight == 0) return new double[]{0, 0};

        double cx = frameWidth / 2.0;
        double cy = frameHeight / 2.0;

        double normalizedX = (pxX - cx) / cx;
        double normalizedY = (cy - pxY) / cy;

        double pitchRad = Math.toRadians(cameraPitchDegrees);
        double forwardDist = cameraHeightInches * Math.tan(pitchRad + (normalizedY * 0.5));
        double lateralDist = normalizedX * forwardDist * 0.5;

        return new double[]{forwardDist, lateralDist};
    }

    public void update() {
        // Hook for periodic updates if needed
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasToUser, Object userContext) {
        Paint paint = new Paint();
        paint.setColor(Color.CYAN);
        paint.setStyle(Paint.Style.FILL);
        paint.setTextSize(40f);

        canvas.drawText("TEcam Embedded Portal Active", 30, 60, paint);
    }

    public void close() {
        FtcDashboard.getInstance().stopCameraStream();
        if (visionPortal != null) {
            visionPortal.close();
        }
        if (hsvMat != null) hsvMat.release();
        if (maskMat != null) maskMat.release();
        if (wrapMaskMat != null) wrapMaskMat.release();
    }
}