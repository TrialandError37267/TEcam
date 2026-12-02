package org.firstinspires.ftc.tecam;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.opencv.imgproc.Moments;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

@Config
public class TEcam implements VisionProcessor {

    // --- Tuning Constants ---
    public static double CAMERA_HEIGHT_INCHES = 9.0;
    public static double CAMERA_PITCH_DEGREES = 25.0;

    public static int RED_H_LOW = 0, RED_H_HIGH = 10;
    public static int BLUE_H_LOW = 100, BLUE_H_HIGH = 130;
    public static int YELLOW_H_LOW = 20, YELLOW_H_HIGH = 35;
    public static int SAT_LOW = 100, SAT_HIGH = 255;
    public static int VAL_LOW = 100, VAL_HIGH = 255;

    // --- Public Outputs ---
    public double redFieldX = -1, redFieldY = -1;
    public double blueFieldX = -1, blueFieldY = -1;
    public double yellowFieldX = -1, yellowFieldY = -1;
    public String statusMessage = "Initialized";

    // Internal Infrastructure
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private Set<String> activeColors = new HashSet<>();

    private Mat hsvMat = new Mat();
    private Mat maskMat = new Mat();
    private int frameWidth = 0;
    private int frameHeight = 0;

    /**
     * Constructor that handles all VisionPortal and Processor setup automatically!
     */
    public TEcam(com.qualcomm.robotcore.hardware.HardwareMap hardwareMap, String webcamName) {
        // Default to tracking all colors
        activeColors.add("RED");
        activeColors.add("BLUE");
        activeColors.add("YELLOW");

        // 1. Build the built-in AprilTag Processor
        aprilTagProcessor = new AprilTagProcessor.Builder().build();

        // 2. Automatically wrap everything inside a self-contained VisionPortal
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, webcamName))
                .addProcessor(aprilTagProcessor)
                .addProcessor(this) // TEcam acts as its own color VisionProcessor
                .build();
    }

    public void setTargetEnabled(String color, boolean enabled) {
        String upper = color.toUpperCase();
        if (enabled) {
            activeColors.add(upper);
        } else {
            activeColors.remove(upper);
        }
    }

    /**
     * Get active AprilTag detections effortlessly from TEcam.
     */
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
        Imgproc.cvtColor(frame, hsvMat, Imgproc.COLOR_RGB2HSV);

        redFieldX = -1; redFieldY = -1;
        blueFieldX = -1; blueFieldY = -1;
        yellowFieldX = -1; yellowFieldY = -1;

        if (activeColors.contains("RED")) {
            double[] redPx = findSphericalObjectCoords(
                    new Scalar(RED_H_LOW, SAT_LOW, VAL_LOW),
                    new Scalar(RED_H_HIGH, SAT_HIGH, VAL_HIGH)
            );
            if (redPx != null) {
                double[] coords = pixelToFieldCoordinates(redPx[0], redPx[1]);
                redFieldX = coords[0];
                redFieldY = coords[1];
            }
        }

        if (activeColors.contains("BLUE")) {
            double[] bluePx = findSphericalObjectCoords(
                    new Scalar(BLUE_H_LOW, SAT_LOW, VAL_LOW),
                    new Scalar(BLUE_H_HIGH, SAT_HIGH, VAL_HIGH)
            );
            if (bluePx != null) {
                double[] coords = pixelToFieldCoordinates(bluePx[0], bluePx[1]);
                blueFieldX = coords[0];
                blueFieldY = coords[1];
            }
        }

        if (activeColors.contains("YELLOW")) {
            double[] yellowPx = findSphericalObjectCoords(
                    new Scalar(YELLOW_H_LOW, SAT_LOW, VAL_LOW),
                    new Scalar(YELLOW_H_HIGH, SAT_HIGH, VAL_HIGH)
            );
            if (yellowPx != null) {
                double[] coords = pixelToFieldCoordinates(yellowPx[0], yellowPx[1]);
                yellowFieldX = coords[0];
                yellowFieldY = coords[1];
            }
        }

        statusMessage = "TEcam Active | Tags: " + getAprilTagDetections().size();
        return frame;
    }

    private double[] findSphericalObjectCoords(Scalar lowerHSV, Scalar upperHSV) {
        Core.inRange(hsvMat, lowerHSV, upperHSV, maskMat);

        List<MatOfPoint> contours = new ArrayList<>();
        Mat hierarchy = new Mat();
        Imgproc.findContours(maskMat, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

        double maxArea = 0;
        Moments bestMoment = null;

        for (MatOfPoint contour : contours) {
            double area = Imgproc.contourArea(contour);
            if (area > 500) {
                Moments mu = Imgproc.moments(contour);
                if (mu.m00 > 0 && area > maxArea) {
                    maxArea = area;
                    bestMoment = mu;
                }
            }
        }

        if (bestMoment != null) {
            double cx = bestMoment.m10 / bestMoment.m00;
            double cy = bestMoment.m01 / bestMoment.m00;
            return new double[]{cx, cy};
        }

        return null;
    }

    private double[] pixelToFieldCoordinates(double pxX, double pxY) {
        if (frameWidth == 0 || frameHeight == 0) return new double[]{0, 0};

        double cx = frameWidth / 2.0;
        double cy = frameHeight / 2.0;

        double normalizedX = (pxX - cx) / cx;
        double normalizedY = (cy - pxY) / cy;

        double pitchRad = Math.toRadians(CAMERA_PITCH_DEGREES);
        double forwardDist = CAMERA_HEIGHT_INCHES * Math.tan(pitchRad + (normalizedY * 0.5));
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
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(5f);

        canvas.drawText("TEcam Embedded Portal Active", 30, 50, paint);
    }

    public void close() {
        if (visionPortal != null) {
            visionPortal.close();
        }
        if (hsvMat != null) hsvMat.release();
        if (maskMat != null) maskMat.release();
    }
}