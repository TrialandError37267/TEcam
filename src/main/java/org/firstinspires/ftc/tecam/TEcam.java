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

public class TEcam implements VisionProcessor {

    // --- Instance Settings (Controlled by the team's OpMode) ---
    public double cameraHeightInches = 9.0;
    public double cameraPitchDegrees = 25.0;

    public boolean flipVertical = false;   // Flips camera upside down
    public boolean flipHorizontal = false; // Flips camera mirror view

    public int redHLow = 0, redHHigh = 10;
    public int blueHLow = 100, blueHHigh = 130;
    public int yellowHLow = 20, yellowHHigh = 35;
    public int satLow = 100, satHigh = 255;
    public int valLow = 100, valHigh = 255;

    // --- Public Coordinates & Status ---
    public double redFieldX = -1, redFieldY = -1;
    public double blueFieldX = -1, blueFieldY = -1;
    public double yellowFieldX = -1, yellowFieldY = -1;
    public String statusMessage = "Initialized";

    private VisionPortal visionPortal;
    private Set<String> activeColors = new HashSet<>();
    private Mat hsvMat = new Mat();
    private Mat maskMat = new Mat();
    private int frameWidth = 0;
    private int frameHeight = 0;

    public TEcam(HardwareMap hardwareMap, String webcamName) {
        activeColors.add("RED");
        activeColors.add("BLUE");
        activeColors.add("YELLOW");

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, webcamName))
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

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        frameWidth = width;
        frameHeight = height;
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        // Apply camera orientation flipping directly to the frame buffer
        if (flipVertical && flipHorizontal) {
            Core.flip(frame, frame, -1);
        } else if (flipVertical) {
            Core.flip(frame, frame, 0);
        } else if (flipHorizontal) {
            Core.flip(frame, frame, 1);
        }

        Imgproc.cvtColor(frame, hsvMat, Imgproc.COLOR_RGB2HSV);

        redFieldX = -1; redFieldY = -1;
        blueFieldX = -1; blueFieldY = -1;
        yellowFieldX = -1; yellowFieldY = -1;

        if (activeColors.contains("RED")) {
            double[] redPx = findSphericalObjectCoords(
                    new Scalar(redHLow, satLow, valLow),
                    new Scalar(redHHigh, satHigh, valHigh)
            );
            if (redPx != null) {
                double[] coords = pixelToFieldCoordinates(redPx[0], redPx[1]);
                redFieldX = coords[0];
                redFieldY = coords[1];
            }
        }

        if (activeColors.contains("BLUE")) {
            double[] bluePx = findSphericalObjectCoords(
                    new Scalar(blueHLow, satLow, valLow),
                    new Scalar(blueHHigh, satHigh, valHigh)
            );
            if (bluePx != null) {
                double[] coords = pixelToFieldCoordinates(bluePx[0], bluePx[1]);
                blueFieldX = coords[0];
                blueFieldY = coords[1];
            }
        }

        if (activeColors.contains("YELLOW")) {
            double[] yellowPx = findSphericalObjectCoords(
                    new Scalar(yellowHLow, satLow, valLow),
                    new Scalar(yellowHHigh, satHigh, valHigh)
            );
            if (yellowPx != null) {
                double[] coords = pixelToFieldCoordinates(yellowPx[0], yellowPx[1]);
                yellowFieldX = coords[0];
                yellowFieldY = coords[1];
            }
        }

        statusMessage = "Tracking active: " + activeColors.toString();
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

        double pitchRad = Math.toRadians(cameraPitchDegrees);
        double forwardDist = cameraHeightInches * Math.tan(pitchRad + (normalizedY * 0.5));
        double lateralDist = normalizedX * forwardDist * 0.5;

        return new double[]{forwardDist, lateralDist};
    }

    public void close() {
        FtcDashboard.getInstance().stopCameraStream();
        if (visionPortal != null) {
            visionPortal.close();
        }
        if (hsvMat != null) hsvMat.release();
        if (maskMat != null) maskMat.release();
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasToUser, Object userContext) {
        Paint paint = new Paint();
        paint.setColor(Color.CYAN);
        paint.setStyle(Paint.Style.FILL);
        paint.setTextSize(40f);

        canvas.drawText("TEcam Active | Colors: " + activeColors.toString(), 50, 100, paint);
    }
}