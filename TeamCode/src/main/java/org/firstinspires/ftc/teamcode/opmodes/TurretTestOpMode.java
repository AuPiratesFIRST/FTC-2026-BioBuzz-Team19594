package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;

/**
 * Diagnostic & Tuning OpMode for testing the Turret motor plugged into Port 0.
 *
 * Hardware Configuration:
 * - Plug motor into Port 0 on the Control Hub / Expansion Hub.
 * - In Driver Station config, name Port 0 as "0" or "turret".
 *
 * Gamepad 1 Controls:
 * - A: Toggle Position PID Control ON / OFF
 * - B: Reset Angle Offset to 0°
 * - X: Set Target Angle to 0° (Center)
 * - Y: Set Target Angle to 90°
 * - D-Pad Left / Right: Step Target Angle -2.5° / +2.5°
 * - D-Pad Up / Down: Set Target Angle +45° / -45°
 * - Left / Right Bumpers: Step Target Angle -15° / +15°
 * - Left Stick X: Manual Motor Throttle Override (-1.0 to 1.0)
 */
@TeleOp(name = "Test: Turret Motor (Port 0)", group = "Diagnostics")
public class TurretTestOpMode extends OpMode {

    private Turret turret;
    private final ElapsedTime runtime = new ElapsedTime();

    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastY = false;
    private boolean lastDLeft = false;
    private boolean lastDRight = false;
    private boolean lastDUp = false;
    private boolean lastDDown = false;
    private boolean lastLB = false;
    private boolean lastRB = false;

    @Override
    public void init() {
        // Construct Turret using NextMotor targeting Port 0 ("0") or "turret"
        NextMotor turretMotor = new NextMotor(RobotController.controlHub(), 0);
        turret = new Turret(turretMotor);
        
        telemetry.addData("Status", "Turret Test OpMode Initialized");
        telemetry.addData("Hardware Target", "Port 0 ('0' or 'turret')");
        telemetry.update();
    }

    @Override
    public void start() {
        runtime.reset();
        if (turret != null) {
            turret.setMode(Turret.Mode.MANUAL_ANGLE);
        }
    }

    @Override
    public void loop() {
        if (turret == null) return;

        // Manual stick drive mode when stick is moved significantly
        double manualStick = -gamepad1.left_stick_x;
        if (Math.abs(manualStick) > 0.1) {
            turret.setManualPower(manualStick * 0.5); // Cap at 50% power for safety
            turret.setMode(Turret.Mode.MANUAL_ANGLE);
        } else {
            // Button controls for PID position targeting

            // A: Toggle Mode (AUTO_AIM vs MANUAL_ANGLE)
            if (gamepad1.a && !lastA) {
                turret.setMode(turret.getMode() == Turret.Mode.AUTO_AIM ? Turret.Mode.MANUAL_ANGLE : Turret.Mode.AUTO_AIM);
            }

            // B: Reset zero angle
            if (gamepad1.b && !lastB) {
                turret.setTargetDegrees(0);
            }

            // X: Preset 0° (Center)
            if (gamepad1.x && !lastX) {
                turret.setMode(Turret.Mode.CENTER);
            }

            // Y: Preset 90°
            if (gamepad1.y && !lastY) {
                turret.setTargetDegrees(90);
            }

            // D-Pad Left / Right: Fine adjustments (2.5°)
            if (gamepad1.dpad_left && !lastDLeft) {
                turret.moveLeft();
            }
            if (gamepad1.dpad_right && !lastDRight) {
                turret.moveRight();
            }

            // D-Pad Up / Down: Presets (+45° / -45°)
            if (gamepad1.dpad_up && !lastDUp) {
                turret.setTargetDegrees(45);
            }
            if (gamepad1.dpad_down && !lastDDown) {
                turret.setTargetDegrees(-45);
            }

            // Bumpers: Coarse adjustments (15°)
            if (gamepad1.left_bumper && !lastLB) {
                turret.setTargetDegrees(turret.getTargetDegrees() - 15);
            }
            if (gamepad1.right_bumper && !lastRB) {
                turret.setTargetDegrees(turret.getTargetDegrees() + 15);
            }
        }

        // Save button states for edge detection
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastDLeft = gamepad1.dpad_left;
        lastDRight = gamepad1.dpad_right;
        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;

        // Update Turret motor control loop
        turret.periodic();

        // Telemetry readout
        telemetry.addLine("=== TURRET MOTOR DIAGNOSTICS (Port 0) ===");
        telemetry.addData("Control Mode", turret.getMode());
        telemetry.addData("Current Angle", "%.2f°", turret.getAngleDegrees());
        telemetry.addData("Raw Angle (Rotations)", "%.3f", turret.getRawAngleDegrees() / 360.0);
        telemetry.addData("Target Angle", "%.2f°", turret.getTargetDegrees());
        telemetry.addData("Angle Error", "%.2f°", turret.getTargetDegrees() - turret.getAngleDegrees());
        telemetry.addData("Velocity", "%.1f deg/s", turret.getDegreesPerSecond());
        telemetry.addData("Current Draw", "%.2f A", turret.getCurrentAmps());

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("A: Toggle Auto-Aim | B: Target 0° | X: CENTER Mode | Y: Target 90°");
        telemetry.addLine("D-Pad Up/Down: +45°/-45° | D-Pad Left/Right: Step ±2.5° | Bumpers: Step ±15°");
        telemetry.addLine("Left Stick X: Manual Power Drive (50% max)");
    }
}
