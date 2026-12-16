package org.firstinspires.ftc.teamcode.opModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.tecam.TEcam;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

@Autonomous(name = "TEcam Auto Example", group = "TEcam")
public class TEcamAutoExample extends LinearOpMode {

    // Set your team's tuned constants once here (no need to touch TEcam.java)
    private static final double CAMERA_HEIGHT_INCHES = 9.5;
    private static final double CAMERA_PITCH_DEGREES = 25.0;
    private static final double FORWARD_OFFSET_INCHES = 0.0;
    private static final double SIDE_OFFSET_INCHES = 0.0;
    private static final double MIN_CONTOUR_AREA = 80.0;
    private static final double MIN_CIRCULARITY = 0.45;
    private static final boolean DRAW_BOUNDING_BOXES = true;
    private static final int ROTATION_DEGREES = 0;

    private static final boolean AUTO_LIGHTING_TUNE = false;
    private static final boolean AUTO_HUE_SHIFT = true;
    private static final boolean AUTO_CAMERA_CONTROLS = true;
    private static final double LIGHTING_ADAPT_RATE = 0.14;
    private static final int VAL_WINDOW_HALF = 80;
    private static final int MAX_HUE_SHIFT = 6;

    private static final int RED_H_LOW = 0, RED_H_HIGH = 12;
    private static final int RED_WRAP_H_LOW = 170, RED_WRAP_H_HIGH = 180;
    private static final int BLUE_H_LOW = 90, BLUE_H_HIGH = 140;
    private static final int YELLOW_H_LOW = 18, YELLOW_H_HIGH = 38;
    private static final int SAT_LOW = 95, SAT_HIGH = 255;
    private static final int VAL_LOW = 85, VAL_HIGH = 255;

    private void syncConfigToTEcam() {
        TEcam.CAMERA_HEIGHT_INCHES = CAMERA_HEIGHT_INCHES;
        TEcam.CAMERA_PITCH_DEGREES = CAMERA_PITCH_DEGREES;
        TEcam.FORWARD_OFFSET_INCHES = FORWARD_OFFSET_INCHES;
        TEcam.SIDE_OFFSET_INCHES = SIDE_OFFSET_INCHES;
        TEcam.MIN_CONTOUR_AREA = MIN_CONTOUR_AREA;
        TEcam.MIN_CIRCULARITY = MIN_CIRCULARITY;
        TEcam.DRAW_BOUNDING_BOXES = DRAW_BOUNDING_BOXES;
        TEcam.ROTATION_DEGREES = ROTATION_DEGREES;

        TEcam.AUTO_LIGHTING_TUNE = AUTO_LIGHTING_TUNE;
        TEcam.AUTO_HUE_SHIFT = AUTO_HUE_SHIFT;
        TEcam.AUTO_CAMERA_CONTROLS = AUTO_CAMERA_CONTROLS;
        TEcam.LIGHTING_ADAPT_RATE = LIGHTING_ADAPT_RATE;
        TEcam.VAL_WINDOW_HALF = VAL_WINDOW_HALF;
        TEcam.MAX_HUE_SHIFT = MAX_HUE_SHIFT;

        TEcam.RED_H_LOW = RED_H_LOW;
        TEcam.RED_H_HIGH = RED_H_HIGH;
        TEcam.RED_WRAP_H_LOW = RED_WRAP_H_LOW;
        TEcam.RED_WRAP_H_HIGH = RED_WRAP_H_HIGH;
        TEcam.BLUE_H_LOW = BLUE_H_LOW;
        TEcam.BLUE_H_HIGH = BLUE_H_HIGH;
        TEcam.YELLOW_H_LOW = YELLOW_H_LOW;
        TEcam.YELLOW_H_HIGH = YELLOW_H_HIGH;
        TEcam.SAT_LOW = SAT_LOW;
        TEcam.SAT_HIGH = SAT_HIGH;
        TEcam.VAL_LOW = VAL_LOW;
        TEcam.VAL_HIGH = VAL_HIGH;
    }

    @Override
    public void runOpMode() {
        syncConfigToTEcam();
        TEcam tecam = new TEcam(hardwareMap, "Webcam 1", true);

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Status", tecam.statusMessage);
            telemetry.addData("Target Red (in)", "(%.1f, %.1f)", tecam.redFieldX, tecam.redFieldY);
            telemetry.update();
        }

        waitForStart();

        // Scan for up to 3 seconds during autonomous
        long scanDeadline = System.currentTimeMillis() + 3000;
        while (opModeIsActive() && System.currentTimeMillis() < scanDeadline) {
            double targetForward = tecam.redFieldX;
            double targetSideways = tecam.redFieldY;
            List<AprilTagDetection> tags = tecam.getAprilTagDetections();

            if (targetForward >= 0) {
                telemetry.addData("Found Red Ball", "Forward: %.1f in, Side: %.1f in", targetForward, targetSideways);
                // Pass (targetForward, targetSideways) into your drive/align routine here
            } else {
                telemetry.addData("Red Ball", "Not in view");
            }

            telemetry.addData("AprilTags Seen", tags.size());
            telemetry.update();
        }

        tecam.close();
    }
}
