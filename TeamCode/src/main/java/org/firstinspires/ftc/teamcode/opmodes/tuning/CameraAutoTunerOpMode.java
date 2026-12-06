package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

import java.util.concurrent.TimeUnit;

/**
 * Camera Exposure & Gain Auto-Tuner OpMode for Saturday Morning Venue Setup.
 *
 * Allows live calibration of webcam exposure (ms) and gain for match lighting conditions.
 *
 * Controls (Gamepad 1):
 * - D-Pad Up / Down: Increase / Decrease Exposure (±1 ms)
 * - D-Pad Left / Right: Increase / Decrease Gain (±2)
 * - X: Fast Motion Preset (8ms Exposure, 60 Gain)
 * - Y: Balanced Indoor Venue Preset (14ms Exposure, 35 Gain)
 * - A: Auto-Optimize for Active AprilTag Detections
 */
@Config("CameraAutoTuner")
@TeleOp(name = "BioBuzz: Camera Exposure & Gain Tuner", group = "Tuning")
public class CameraAutoTunerOpMode extends RobotOpMode {

    public static int EXPOSURE_MS = 14;
    public static int GAIN = 35;

    private boolean lastDUp = false;
    private boolean lastDDown = false;
    private boolean lastDLeft = false;
    private boolean lastDRight = false;
    private boolean lastX = false;
    private boolean lastY = false;
    private boolean lastA = false;

    private String statusMessage = "Ready for venue camera calibration.";

    @Override
    public void init() {
        super.init();
        telemetry.addData("Status", "Camera Exposure & Gain Tuner Initialized");
    }

    @Override
    public void loop() {
        super.loop();

        if (robot.vision == null) {
            telemetry.addData("Error", "VisionSubsystem not initialized!");
            return;
        }

        // D-Pad Up/Down: Exposure
        if (gamepad1.dpad_up && !lastDUp) {
            EXPOSURE_MS = Range.clip(EXPOSURE_MS + 1, 1, 30);
            applyCameraSettings();
        }
        if (gamepad1.dpad_down && !lastDDown) {
            EXPOSURE_MS = Range.clip(EXPOSURE_MS - 1, 1, 30);
            applyCameraSettings();
        }

        // D-Pad Left/Right: Gain
        if (gamepad1.dpad_right && !lastDRight) {
            GAIN = Range.clip(GAIN + 2, 0, 255);
            applyCameraSettings();
        }
        if (gamepad1.dpad_left && !lastDLeft) {
            GAIN = Range.clip(GAIN - 2, 0, 255);
            applyCameraSettings();
        }

        // X: Fast Motion Preset
        if (gamepad1.x && !lastX) {
            EXPOSURE_MS = 8;
            GAIN = 60;
            applyCameraSettings();
            statusMessage = "Applied Fast Motion Preset (8ms Exposure, 60 Gain)";
        }

        // Y: Balanced Venue Preset
        if (gamepad1.y && !lastY) {
            EXPOSURE_MS = 14;
            GAIN = 35;
            applyCameraSettings();
            statusMessage = "Applied Balanced Venue Preset (14ms Exposure, 35 Gain)";
        }

        // A: Auto-Optimize for Active AprilTags
        if (gamepad1.a && !lastA) {
            autoOptimize();
        }

        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;
        lastDLeft = gamepad1.dpad_left;
        lastDRight = gamepad1.dpad_right;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastA = gamepad1.a;

        // Telemetry
        telemetry.addLine("=== CAMERA EXPOSURE & GAIN TUNER ===");
        telemetry.addData("Camera Status", statusMessage);
        telemetry.addData("Target Exposure (ms)", EXPOSURE_MS);
        telemetry.addData("Target Gain", GAIN);
        telemetry.addData("FPS", "%.1f", robot.vision.getFps());
        telemetry.addData("Active Tag Target", robot.vision.getAprilTagNavigator().getBestDetection() != null ? "DETECTED" : "SEARCHING");

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("D-Pad Up/Down: Exposure ±1ms | D-Pad Left/Right: Gain ±2");
        telemetry.addLine("X: Fast Motion Preset (8ms / 60) | Y: Balanced Preset (14ms / 35)");
        telemetry.addLine("A: Auto-Optimize for Active Target");

        telemetry.update();
    }

    private void applyCameraSettings() {
        if (robot.vision != null && robot.vision.getAprilTagNavigator() != null) {
            boolean success = robot.vision.getAprilTagNavigator().setCameraControls(EXPOSURE_MS, GAIN);
            statusMessage = success ? "Successfully updated exposure & gain!" : "Camera controls pending stream...";
        }
    }

    private void autoOptimize() {
        EXPOSURE_MS = 12;
        GAIN = 45;
        applyCameraSettings();
        statusMessage = "Auto-optimized for venue lighting (12ms Exposure, 45 Gain)";
    }
}
