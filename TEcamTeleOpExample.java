package org.firstinspires.ftc.teamcode.opModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.tecam.TEcam;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

@Config
@TeleOp(name = "TEcam TeleOp Example", group = "TEcam")
public class TEcamTeleOpExample extends LinearOpMode {

    // Tune these live in FTC Dashboard or paste your saved values here
    public static double CAMERA_HEIGHT_INCHES = 9.5;
    public static double CAMERA_PITCH_DEGREES = 25.0;
    public static double FORWARD_OFFSET_INCHES = 0.0;
    public static double SIDE_OFFSET_INCHES = 0.0;
    public static double MIN_CONTOUR_AREA = 80.0;
    public static double MIN_CIRCULARITY = 0.45;
    public static boolean DRAW_BOUNDING_BOXES = true;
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
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        syncConfigToTEcam();
        TEcam tecam = new TEcam(hardwareMap, "Webcam 1", true);

        telemetry.addLine("TEcam TeleOp Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            syncConfigToTEcam();

            // Example: toggle Red detection with gamepad1 A / B
            if (gamepad1.a) {
                tecam.setTargetEnabled("RED", true);
            } else if (gamepad1.b) {
                tecam.setTargetEnabled("RED", false);
            }

            List<AprilTagDetection> tags = tecam.getAprilTagDetections();

            telemetry.addData("Boxed Color", tecam.boxedColor);
            telemetry.addData("Red Ball (in)", "(%.1f, %.1f)", tecam.redFieldX, tecam.redFieldY);
            telemetry.addData("Blue Ball (in)", "(%.1f, %.1f)", tecam.blueFieldX, tecam.blueFieldY);
            telemetry.addData("Yellow Ball (in)", "(%.1f, %.1f)", tecam.yellowFieldX, tecam.yellowFieldY);
            telemetry.addData("AprilTags Seen", tags.size());
            telemetry.addData("Status", tecam.statusMessage);
            telemetry.update();
        }

        tecam.close();
    }
}
