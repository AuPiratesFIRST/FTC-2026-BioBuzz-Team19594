package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

/**
 * Diagnostic OpMode for tuning Turret PID gains (kP, kD, kS) live on FTC Dashboard or Gamepad.
 *
 * Controls:
 * - D-Pad Up / Down: Adjust kP (±0.005)
 * - D-Pad Left / Right: Adjust kD (±0.0002)
 * - Left / Right Bumpers: Adjust kS (±0.01)
 * - X: Target 0° (Center)
 * - Y: Target +90°
 * - A: Target -90°
 * - B: Target +45°
 */
@Config("TurretPidTuner")
@TeleOp(name = "Tuner: Turret PID (kP & kD)", group = "Tuning")
public class TurretPidTunerOpMode extends OpMode {

    public static double TUNED_KP = 0.050;
    public static double TUNED_KD = 0.001;
    public static double TUNED_KS = 0.05;

    private Turret turret;
    private double testTargetDegrees = 0.0;

    private boolean lastDUp = false;
    private boolean lastDDown = false;
    private boolean lastDLeft = false;
    private boolean lastDRight = false;
    private boolean lastLB = false;
    private boolean lastRB = false;
    private boolean lastX = false;
    private boolean lastY = false;
    private boolean lastA = false;
    private boolean lastB = false;

    @Override
    public void init() {
        try {
            turret = new Turret("turret");
            turret.setMode(Turret.Mode.MANUAL_ANGLE);
        } catch (Exception e) {
            telemetry.addData("Error", "Failed to initialize Turret: " + e.getMessage());
        }

        telemetry.addData("Status", "Turret PID Tuner Initialized");
        telemetry.addData("kP", TUNED_KP);
        telemetry.addData("kD", TUNED_KD);
        telemetry.addData("kS", TUNED_KS);
        telemetry.update();
    }

    @Override
    public void loop() {
        if (turret == null) return;

        // D-Pad Up / Down: Adjust kP
        if (gamepad1.dpad_up && !lastDUp) {
            TUNED_KP += 0.005;
        }
        if (gamepad1.dpad_down && !lastDDown) {
            TUNED_KP = Math.max(0, TUNED_KP - 0.005);
        }

        // D-Pad Left / Right: Adjust kD
        if (gamepad1.dpad_right && !lastDRight) {
            TUNED_KD += 0.0002;
        }
        if (gamepad1.dpad_left && !lastDLeft) {
            TUNED_KD = Math.max(0, TUNED_KD - 0.0002);
        }

        // Bumpers: Adjust kS (Feedforward)
        if (gamepad1.right_bumper && !lastRB) {
            TUNED_KS += 0.01;
        }
        if (gamepad1.left_bumper && !lastLB) {
            TUNED_KS = Math.max(0, TUNED_KS - 0.01);
        }

        // Test Targets (Step Response)
        if (gamepad1.x && !lastX) {
            testTargetDegrees = 0.0;
        }
        if (gamepad1.y && !lastY) {
            testTargetDegrees = 90.0;
        }
        if (gamepad1.a && !lastA) {
            testTargetDegrees = -90.0;
        }
        if (gamepad1.b && !lastB) {
            testTargetDegrees = 45.0;
        }

        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;
        lastDLeft = gamepad1.dpad_left;
        lastDRight = gamepad1.dpad_right;
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastA = gamepad1.a;
        lastB = gamepad1.b;

        // Apply tuned static values to Turret subsystem
        Turret.kP = TUNED_KP;
        Turret.kD = TUNED_KD;

        // Set target angle and update
        turret.setTargetDegrees(testTargetDegrees);
        turret.periodic();

        // Readouts
        double currentAngle = turret.getAngleDegrees();
        double error = testTargetDegrees - currentAngle;

        telemetry.addLine("=== TURRET PID & FEEDFORWARD TUNER ===");
        telemetry.addData("Active kP", "%.4f (D-Pad Up/Down ±0.005)", TUNED_KP);
        telemetry.addData("Active kD", "%.4f (D-Pad Left/Right ±0.0002)", TUNED_KD);
        telemetry.addData("Active kS", "%.2f (Bumpers ±0.01)", TUNED_KS);

        telemetry.addLine("\n=== STEP RESPONSE PERFORMANCE ===");
        telemetry.addData("Target Angle", "%.1f°", testTargetDegrees);
        telemetry.addData("Current Angle", "%.2f°", currentAngle);
        telemetry.addData("Position Error", "%.2f°", error);

        telemetry.addLine("\n=== TARGET PRESETS ===");
        telemetry.addLine("X: Target 0° | Y: Target +90° | A: Target -90° | B: Target +45°");
    }
}
