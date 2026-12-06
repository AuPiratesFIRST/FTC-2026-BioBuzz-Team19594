package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.sensors.OverCenterHood;

/**
 * Diagnostic & Calibration OpMode for zeroing the goBILDA 25-4 Super Speed Servo Over-Center Hood Linkage.
 *
 * Controls:
 * - D-Pad Up / Down: Step Servo Position ±0.01 (Fine)
 * - D-Pad Left / Right: Step Servo Position ±0.05 (Coarse)
 * - X (Gamepad 1): Jump to SMALL_BALL Over-Center Preset
 * - Y (Gamepad 1): Jump to LARGE_BALL Retracted Preset
 * - B (Gamepad 1): Save current position as HOOD_SMALL_BALL_POS
 * - A (Gamepad 1): Save current position as HOOD_LARGE_BALL_POS
 */
@Config("HoodLinkageTuner")
@TeleOp(name = "Tuner: Hood Linkage Zero & Calibration", group = "Diagnostics")
public class HoodLinkageZeroOpMode extends OpMode {

    public static double TEST_SERVO_POS = 0.50;

    private OverCenterHood hood;

    private boolean lastDUp = false;
    private boolean lastDDown = false;
    private boolean lastDLeft = false;
    private boolean lastDRight = false;
    private boolean lastX = false;
    private boolean lastY = false;
    private boolean lastB = false;
    private boolean lastA = false;

    @Override
    public void init() {
        try {
            hood = new OverCenterHood(hardwareMap, "hoodServo", "hood_servo");
            TEST_SERVO_POS = hood.getCurrentTarget();
        } catch (Exception e) {
            telemetry.addData("Error", "Failed to initialize OverCenterHood: " + e.getMessage());
        }

        telemetry.addData("Status", "Hood Linkage Tuner Initialized");
        telemetry.addData("Current Small Ball Pos", OverCenterHood.HOOD_SMALL_BALL_POS);
        telemetry.addData("Current Large Ball Pos", OverCenterHood.HOOD_LARGE_BALL_POS);
        telemetry.update();
    }

    @Override
    public void loop() {
        if (hood == null) return;

        // D-Pad Up / Down: Step ±0.01 (Fine)
        if (gamepad1.dpad_up && !lastDUp) {
            TEST_SERVO_POS = Range.clip(TEST_SERVO_POS + 0.01, 0.0, 1.0);
            hood.setPosition(TEST_SERVO_POS);
        }
        if (gamepad1.dpad_down && !lastDDown) {
            TEST_SERVO_POS = Range.clip(TEST_SERVO_POS - 0.01, 0.0, 1.0);
            hood.setPosition(TEST_SERVO_POS);
        }

        // D-Pad Left / Right: Step ±0.05 (Coarse)
        if (gamepad1.dpad_right && !lastDRight) {
            TEST_SERVO_POS = Range.clip(TEST_SERVO_POS + 0.05, 0.0, 1.0);
            hood.setPosition(TEST_SERVO_POS);
        }
        if (gamepad1.dpad_left && !lastDLeft) {
            TEST_SERVO_POS = Range.clip(TEST_SERVO_POS - 0.05, 0.0, 1.0);
            hood.setPosition(TEST_SERVO_POS);
        }

        // X / Y: Preset Jump
        if (gamepad1.x && !lastX) {
            TEST_SERVO_POS = OverCenterHood.HOOD_SMALL_BALL_POS;
            hood.setPosition(TEST_SERVO_POS);
        }
        if (gamepad1.y && !lastY) {
            TEST_SERVO_POS = OverCenterHood.HOOD_LARGE_BALL_POS;
            hood.setPosition(TEST_SERVO_POS);
        }

        // B: Save current position as SMALL BALL Over-Center Pos
        if (gamepad1.b && !lastB) {
            OverCenterHood.HOOD_SMALL_BALL_POS = TEST_SERVO_POS;
            gamepad1.rumble(300);
        }

        // A: Save current position as LARGE BALL Pos
        if (gamepad1.a && !lastA) {
            OverCenterHood.HOOD_LARGE_BALL_POS = TEST_SERVO_POS;
            gamepad1.rumble(300);
        }

        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;
        lastDLeft = gamepad1.dpad_left;
        lastDRight = gamepad1.dpad_right;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastB = gamepad1.b;
        lastA = gamepad1.a;

        // Compute PWM Microseconds (500us - 2500us for goBILDA 2000 Series Servo)
        double pwmUs = 500.0 + (TEST_SERVO_POS * 2000.0);

        telemetry.addLine("=== HOOD LINKAGE OVER-CENTER ZEROING ===");
        telemetry.addData("Live Servo Position", "%.3f (%.0f us PWM)", TEST_SERVO_POS, pwmUs);
        telemetry.addData("Linkage Lock State", hood.isOverCenterLocked() ? "LOCKED OVER-CENTER (Small Pollen)" : "RETRACTED (Large Ball)");

        telemetry.addLine("\n=== CALIBRATED CONSTANTS ===");
        telemetry.addData("HOOD_SMALL_BALL_POS (Press B to set)", "%.3f", OverCenterHood.HOOD_SMALL_BALL_POS);
        telemetry.addData("HOOD_LARGE_BALL_POS (Press A to set)", "%.3f", OverCenterHood.HOOD_LARGE_BALL_POS);

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("D-Pad Up/Down: Step ±0.01 | D-Pad Left/Right: Step ±0.05");
        telemetry.addLine("X: Jump Small Preset | Y: Jump Large Preset");
        telemetry.addLine("B: Save Position as SMALL_BALL | A: Save Position as LARGE_BALL");
    }
}
