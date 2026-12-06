package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static dev.nextftc.units.Units.RotationsPerSecond;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;

import java.util.Locale;

import dev.nextftc.units.measuretypes.AngularVelocity;

/**
 * Interactive Live PID & kP Tuner OpMode for Flywheel Velocity Control.
 *
 * Allows live tuning of kP, kV, kS gains via Gamepad & FTC Dashboard.
 *
 * Controls (Gamepad 1):
 * - A: Toggle Flywheel ON / OFF
 * - D-Pad Up / Down: Increase / Decrease kP gain (±0.001)
 * - Bumpers: Nudge kV feedforward (±0.0005)
 * - D-Pad Left / Right: Increase / Decrease Target Speed (±5 RPS / ~300 RPM)
 * - X: Low Speed Preset (25 RPS / 1500 RPM)
 * - Y: High Speed Preset (45 RPS / 2700 RPM)
 */
@Config("FlywheelPidTuner")
@TeleOp(name = "BioBuzz: Flywheel kP & PID Tuner", group = "Tuning")
public class FlywheelPidTunerOpMode extends RobotOpMode {

    public static double TEST_TARGET_RPS = 35.0; // ~2100 RPM

    private boolean flywheelOn = false;
    private final ElapsedTime timer = new ElapsedTime();

    private boolean lastA = false;
    private boolean lastX = false;
    private boolean lastY = false;
    private boolean lastDUp = false;
    private boolean lastDDown = false;
    private boolean lastDLeft = false;
    private boolean lastDRight = false;
    private boolean lastLB = false;
    private boolean lastRB = false;

    private double maxVelErrorRps = 0;
    private String statusMsg = "Ready for live kP & kV tuning.";

    @Override
    public void init() {
        super.init();
        telemetry.addData("Status", "Flywheel kP Tuner Initialized");
    }

    @Override
    public void start() {
        super.start();
        timer.reset();
    }

    @Override
    public void loop() {
        super.loop();

        if (robot.flywheel == null) {
            telemetry.addData("Error", "Flywheel subsystem not initialized!");
            return;
        }

        // A: Toggle Flywheel ON / OFF
        if (gamepad1.a && !lastA) {
            flywheelOn = !flywheelOn;
            if (flywheelOn) {
                robot.flywheel.setManualRps(TEST_TARGET_RPS);
                maxVelErrorRps = 0;
                timer.reset();
                statusMsg = "Flywheel Activated!";
            } else {
                robot.flywheel.deactivate();
                statusMsg = "Flywheel Deactivated.";
            }
        }

        // X / Y: Presets
        if (gamepad1.x && !lastX) {
            TEST_TARGET_RPS = 25.0;
            flywheelOn = true;
            robot.flywheel.setManualRps(TEST_TARGET_RPS);
        }
        if (gamepad1.y && !lastY) {
            TEST_TARGET_RPS = 45.0;
            flywheelOn = true;
            robot.flywheel.setManualRps(TEST_TARGET_RPS);
        }

        // D-Pad Up / Down: Adjust kP Gain (±0.001)
        if (gamepad1.dpad_up && !lastDUp) {
            Flywheel.kP += 0.001;
            statusMsg = String.format(Locale.US, "Increased kP to %.5f", Flywheel.kP);
        }
        if (gamepad1.dpad_down && !lastDDown) {
            Flywheel.kP = Math.max(0, Flywheel.kP - 0.001);
            statusMsg = String.format(Locale.US, "Decreased kP to %.5f", Flywheel.kP);
        }

        // Bumpers: Adjust kV Feedforward (±0.0005)
        if (gamepad1.right_bumper && !lastRB) {
            Flywheel.kV += 0.0005;
            statusMsg = String.format(Locale.US, "Increased kV to %.8f", Flywheel.kV);
        }
        if (gamepad1.left_bumper && !lastLB) {
            Flywheel.kV = Math.max(0, Flywheel.kV - 0.0005);
            statusMsg = String.format(Locale.US, "Decreased kV to %.8f", Flywheel.kV);
        }

        // D-Pad Left / Right: Adjust Target Speed (±5 RPS)
        if (gamepad1.dpad_right && !lastDRight) {
            TEST_TARGET_RPS += 5.0;
            if (flywheelOn) robot.flywheel.setManualRps(TEST_TARGET_RPS);
        }
        if (gamepad1.dpad_left && !lastDLeft) {
            TEST_TARGET_RPS = Math.max(5, TEST_TARGET_RPS - 5.0);
            if (flywheelOn) robot.flywheel.setManualRps(TEST_TARGET_RPS);
        }

        lastA = gamepad1.a;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;
        lastDLeft = gamepad1.dpad_left;
        lastDRight = gamepad1.dpad_right;
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;

        // Apply updated kP to subsystem
        robot.flywheel.setManualRps(flywheelOn ? TEST_TARGET_RPS : 0);

        // Readouts
        AngularVelocity currentVel = robot.flywheel.getCurrentAngularVel();
        double currentRps = (currentVel != null) ? currentVel.into(RotationsPerSecond) : 0.0;
        double errorRps = TEST_TARGET_RPS - currentRps;

        if (flywheelOn && timer.seconds() > 0.5) {
            maxVelErrorRps = Math.max(maxVelErrorRps, Math.abs(errorRps));
        }

        telemetry.addLine("=== FLYWHEEL kP & PID TUNER ===");
        telemetry.addData("State", flywheelOn ? "RUNNING (ON)" : "STOPPED (OFF)");
        telemetry.addData("Active kP Gain", "%.5f", Flywheel.kP);
        telemetry.addData("Active kV Feedforward", "%.8f", Flywheel.kV);
        telemetry.addData("Active kS Feedforward", "%.5f", Flywheel.kS);
        telemetry.addData("Target Velocity", "%.1f RPS (%.0f RPM)", TEST_TARGET_RPS, TEST_TARGET_RPS * 60.0);
        telemetry.addData("Current Velocity", "%.1f RPS (%.0f RPM)", currentRps, currentRps * 60.0);
        telemetry.addData("Velocity Error", "%.2f RPS (%.0f RPM)", errorRps, errorRps * 60.0);
        telemetry.addData("Peak Error", "%.2f RPS", maxVelErrorRps);
        telemetry.addData("At Target (Ready)", robot.flywheel.isReady() ? "YES (READY TO FIRE)" : "NO");

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("A: Toggle ON/OFF | D-Pad Up/Down: Adjust kP ±0.001");
        telemetry.addLine("Bumpers: Adjust kV Feedforward ±0.0005");
        telemetry.addLine("D-Pad Left/Right: Adjust Speed ±5 RPS (~300 RPM)");
        telemetry.addLine("X: 25 RPS Preset | Y: 45 RPS Preset");

        telemetry.update();
    }
}
