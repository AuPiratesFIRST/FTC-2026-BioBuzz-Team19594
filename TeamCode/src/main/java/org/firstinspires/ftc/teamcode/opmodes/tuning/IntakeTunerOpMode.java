package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;

import java.util.Locale;

/**
 * Interactive Live Tuner & Diagnostic OpMode for Intake Velocity Loops and Anti-Jam Current Sensing.
 *
 * Controls (Gamepad 1):
 * - A: Toggle Intake ON / OFF
 * - B: Trigger Manual Reverse Test
 * - X: Toggle Closed-Loop Velocity Control vs. Open-Loop Power Mode
 * - Y: Toggle Automatic Anti-Jam Current Sensing
 * - D-Pad Up / Down: Adjust Upper Target Velocity (±100 ticks/s)
 * - D-Pad Left / Right: Adjust Lower Target Velocity (±100 ticks/s)
 * - Left / Right Bumpers: Adjust Jam Current Threshold (±0.5 Amps)
 */
@Config("IntakeTuner")
@TeleOp(name = "BioBuzz: Intake Velocity & Anti-Jam Tuner", group = "Tuning")
public class IntakeTunerOpMode extends RobotOpMode {

    private boolean intakeOn = false;

    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastY = false;
    private boolean lastDUp = false;
    private boolean lastDDown = false;
    private boolean lastDLeft = false;
    private boolean lastDRight = false;
    private boolean lastLB = false;
    private boolean lastRB = false;

    private String statusMsg = "Ready for Intake Velocity & Anti-Jam Tuning.";

    @Override
    public void init() {
        super.init();
        telemetry.addData("Status", "Intake Tuner OpMode Initialized");
    }

    @Override
    public void loop() {
        super.loop();

        if (robot.intake == null) {
            telemetry.addData("Error", "Intake subsystem not initialized!");
            return;
        }

        // A Button: Toggle Intake ON / OFF
        if (gamepad1.a && !lastA) {
            intakeOn = !intakeOn;
            if (intakeOn) {
                robot.intake.on().execute();
                statusMsg = "Intake Activated (ON)!";
            } else {
                robot.intake.off().execute();
                statusMsg = "Intake Deactivated (OFF).";
            }
        }

        // B Button: Manual Reverse Test
        if (gamepad1.b && !lastB) {
            robot.intake.reverse().execute();
            statusMsg = "Intake Manual Reverse Pulse Triggered.";
        }

        // X Button: Toggle Velocity Control vs Power Mode
        if (gamepad1.x && !lastX) {
            Intake.useVelocityControl = !Intake.useVelocityControl;
            statusMsg = Intake.useVelocityControl
                    ? "Mode: CLOSED-LOOP VELOCITY (Requires Encoders)"
                    : "Mode: OPEN-LOOP POWER (Works with/without Encoders)";
            if (intakeOn) robot.intake.on().execute();
        }

        // Y Button: Toggle Auto-Unjam
        if (gamepad1.y && !lastY) {
            Intake.enableAutoUnjam = !Intake.enableAutoUnjam;
            statusMsg = Intake.enableAutoUnjam
                    ? "Auto-Unjam Current Sensing: ENABLED"
                    : "Auto-Unjam Current Sensing: DISABLED";
        }

        // D-Pad Up / Down: Upper Shaft Target Velocity (±100 ticks/s)
        if (gamepad1.dpad_up && !lastDUp) {
            Intake.UPPER_TARGET_VELOCITY += 100.0;
            statusMsg = String.format(Locale.US, "Upper Target Velocity: %.0f ticks/s", Intake.UPPER_TARGET_VELOCITY);
            if (intakeOn) robot.intake.on().execute();
        }
        if (gamepad1.dpad_down && !lastDDown) {
            Intake.UPPER_TARGET_VELOCITY = Math.max(100.0, Intake.UPPER_TARGET_VELOCITY - 100.0);
            statusMsg = String.format(Locale.US, "Upper Target Velocity: %.0f ticks/s", Intake.UPPER_TARGET_VELOCITY);
            if (intakeOn) robot.intake.on().execute();
        }

        // D-Pad Left / Right: Lower Shaft Target Velocity (±100 ticks/s)
        if (gamepad1.dpad_right && !lastDRight) {
            Intake.LOWER_TARGET_VELOCITY += 100.0;
            statusMsg = String.format(Locale.US, "Lower Target Velocity: %.0f ticks/s", Intake.LOWER_TARGET_VELOCITY);
            if (intakeOn) robot.intake.on().execute();
        }
        if (gamepad1.dpad_left && !lastDLeft) {
            Intake.LOWER_TARGET_VELOCITY = Math.max(100.0, Intake.LOWER_TARGET_VELOCITY - 100.0);
            statusMsg = String.format(Locale.US, "Lower Target Velocity: %.0f ticks/s", Intake.LOWER_TARGET_VELOCITY);
            if (intakeOn) robot.intake.on().execute();
        }

        // Bumpers: Jam Current Threshold (±0.5 Amps)
        if (gamepad1.right_bumper && !lastRB) {
            Intake.JAM_CURRENT_THRESHOLD_AMPS += 0.5;
            statusMsg = String.format(Locale.US, "Jam Current Threshold: %.1f Amps", Intake.JAM_CURRENT_THRESHOLD_AMPS);
        }
        if (gamepad1.left_bumper && !lastLB) {
            Intake.JAM_CURRENT_THRESHOLD_AMPS = Math.max(1.0, Intake.JAM_CURRENT_THRESHOLD_AMPS - 0.5);
            statusMsg = String.format(Locale.US, "Jam Current Threshold: %.1f Amps", Intake.JAM_CURRENT_THRESHOLD_AMPS);
        }

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;
        lastDLeft = gamepad1.dpad_left;
        lastDRight = gamepad1.dpad_right;
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;

        // Diagnostics
        double lowerCurrent = robot.intake.lower.getCurrent();
        double upperCurrent = robot.intake.upper.getCurrent();
        double lowerVel = robot.intake.lower.getVelocity();
        double upperVel = robot.intake.upper.getVelocity();

        telemetry.addLine("=== INTAKE VELOCITY & ANTI-JAM TUNER ===");
        telemetry.addData("Intake State", intakeOn ? "RUNNING (ON)" : "STOPPED (OFF)");
        telemetry.addData("Control Mode", Intake.useVelocityControl ? "CLOSED-LOOP VELOCITY" : "OPEN-LOOP POWER");
        telemetry.addData("Auto-Unjam Sensing", Intake.enableAutoUnjam ? "ACTIVE" : "DISABLED");
        telemetry.addData("Jam Current Threshold", "%.1f Amps", Intake.JAM_CURRENT_THRESHOLD_AMPS);

        telemetry.addLine("\n=== LOWER INTAKE SHAFT ===");
        telemetry.addData("Target Velocity", "%.0f ticks/s", Intake.LOWER_TARGET_VELOCITY);
        telemetry.addData("Current Velocity", "%.0f ticks/s", lowerVel);
        telemetry.addData("Motor Current", "%.2f Amps", lowerCurrent);

        telemetry.addLine("\n=== UPPER INTAKE SHAFT ===");
        telemetry.addData("Target Velocity", "%.0f ticks/s", Intake.UPPER_TARGET_VELOCITY);
        telemetry.addData("Current Velocity", "%.0f ticks/s", upperVel);
        telemetry.addData("Motor Current", "%.2f Amps", upperCurrent);

        telemetry.addData("Auto-Unjam Status", robot.intake.isAutoUnjamming() ? "UNJAMMING (REVERSING)" : "NORMAL");
        telemetry.addData("Status", statusMsg);

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("A: Toggle ON/OFF | B: Reverse Test | X: Toggle Mode | Y: Toggle Auto-Unjam");
        telemetry.addLine("D-Pad Up/Down: Upper Velocity ±100 | D-Pad Left/Right: Lower Velocity ±100");
        telemetry.addLine("Bumpers: Jam Threshold Amps ±0.5A");

        telemetry.update();
    }
}
