package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import static dev.nextftc.units.Units.RotationsPerSecond;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;

import dev.nextftc.units.measuretypes.AngularVelocity;

/**
 * Diagnostic OpMode for testing Flywheel motor spin-up, velocity control, and direction.
 *
 * Controls:
 * - A: Toggle Flywheel ON / OFF
 * - D-Pad Up / Down: Increase / Decrease Target Speed (±5 RPS / ~300 RPM)
 * - X: Preset Low Speed (25 RPS / 1500 RPM)
 * - Y: Preset High Speed (45 RPS / 2700 RPM)
 */
@Config("FlywheelTest")
@TeleOp(name = "Test: Flywheel Shooter", group = "Diagnostics")
public class FlywheelTestOpMode extends OpMode {

    public static double TEST_TARGET_RPS = 35.0; // ~2100 RPM

    private Flywheel flywheel;
    private boolean flywheelOn = false;

    private boolean lastA = false;
    private boolean lastX = false;
    private boolean lastY = false;
    private boolean lastDUp = false;
    private boolean lastDDown = false;

    @Override
    public void init() {
        try {
            flywheel = new Flywheel();
        } catch (Exception e) {
            telemetry.addData("Error", "Failed to initialize Flywheel: " + e.getMessage());
        }

        telemetry.addData("Status", "Flywheel Test OpMode Initialized");
        telemetry.addData("Target RPS", TEST_TARGET_RPS);
        telemetry.update();
    }

    @Override
    public void loop() {
        if (flywheel == null) return;

        // A: Toggle Flywheel ON/OFF
        if (gamepad1.a && !lastA) {
            flywheelOn = !flywheelOn;
            if (flywheelOn) {
                flywheel.activate();
            } else {
                flywheel.deactivate();
            }
        }

        // X / Y: Speed Presets
        if (gamepad1.x && !lastX) {
            TEST_TARGET_RPS = 25.0;
            flywheelOn = true;
            flywheel.activate();
        }
        if (gamepad1.y && !lastY) {
            TEST_TARGET_RPS = 45.0;
            flywheelOn = true;
            flywheel.activate();
        }

        // D-Pad Up / Down: Adjust Target Velocity (±5 RPS)
        if (gamepad1.dpad_up && !lastDUp) {
            TEST_TARGET_RPS += 5.0;
        }
        if (gamepad1.dpad_down && !lastDDown) {
            TEST_TARGET_RPS = Math.max(0, TEST_TARGET_RPS - 5.0);
        }

        lastA = gamepad1.a;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;

        // Apply Target Power when ON
        if (flywheelOn) {
            flywheel.setManualRps(TEST_TARGET_RPS);
        } else {
            flywheel.deactivate();
        }

        // Update flywheel motor
        flywheel.periodic();

        // Readouts
        AngularVelocity currentVel = flywheel.getCurrentAngularVel();
        double currentRps = (currentVel != null) ? currentVel.into(RotationsPerSecond) : 0.0;
        double currentRpm = currentRps * 60.0;
        double targetRpm = TEST_TARGET_RPS * 60.0;

        telemetry.addLine("=== FLYWHEEL SHOOTER DIAGNOSTICS ===");
        telemetry.addData("State", flywheelOn ? "RUNNING (ON)" : "STOPPED (OFF)");
        telemetry.addData("Target Velocity", "%.1f RPS (%.0f RPM)", TEST_TARGET_RPS, targetRpm);
        telemetry.addData("Current Velocity", "%.1f RPS (%.0f RPM)", currentRps, currentRpm);
        telemetry.addData("Velocity Error", "%.1f RPS (%.0f RPM)", TEST_TARGET_RPS - currentRps, targetRpm - currentRpm);
        telemetry.addData("At Ready Threshold (±200 RPM)", flywheel.isReady() ? "YES - READY TO FIRE" : "NO");

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("A: Toggle ON/OFF | X: Low Speed (25 RPS) | Y: High Speed (45 RPS)");
        telemetry.addLine("D-Pad Up/Down: Step Speed ±5 RPS (~300 RPM)");
    }
}
