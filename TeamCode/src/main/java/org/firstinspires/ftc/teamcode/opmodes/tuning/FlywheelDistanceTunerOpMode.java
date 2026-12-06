package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.util.VelocityCompensationCalculator;

import java.util.Locale;

/**
 * Interactive Flywheel Distance & Pose Calibration OpMode.
 *
 * Automatically drives the robot to each calibration pose in tablePositions,
 * aims the turret, spins the flywheel to the calculated speed, and lets you test
 * and tune speed values at each distance live on the field!
 *
 * Controls (Gamepad 1):
 * - D-Pad Right: Drive automatically to NEXT calibration pose
 * - D-Pad Left: Drive automatically to PREVIOUS calibration pose
 * - D-Pad Up / Down: Adjust Flywheel Speed at current pose (±25 ticks/s ~ ±50 RPM)
 * - Right Trigger / X: Fire Test Burst Shot
 * - Y Button: Save & Rebuild Interpolated Speed Curve
 */
@Config("FlywheelDistanceTuner")
@TeleOp(name = "BioBuzz: Flywheel Distance & Pose Calibrator", group = "Tuning")
public class FlywheelDistanceTunerOpMode extends RobotOpMode {

    private int currentPoseIndex = 0;

    private boolean lastDRight = false;
    private boolean lastDLeft = false;
    private boolean lastDUp = false;
    private boolean lastDDown = false;
    private boolean lastY = false;

    private String statusStr = "Initialized. Use D-Pad Right/Left to drive to calibration poses.";

    @Override
    public void init() {
        super.init();

        if (robot.turret != null) {
            robot.turret.setMode(Turret.Mode.AUTO_AIM);
        }
        if (robot.flywheel != null) {
            robot.flywheel.setMode(Flywheel.Mode.VELOCITY);
        }
    }

    @Override
    public void start() {
        super.start();
        driveToCurrentPose();
    }

    @Override
    public void loop() {
        super.loop();

        if (robot.drivetrain == null) {
            telemetry.addData("Error", "Drivetrain not initialized!");
            return;
        }

        Pose[] poses = VelocityCompensationCalculator.tablePositions;
        double[] speeds = VelocityCompensationCalculator.flywheelSpeedValues;

        // D-Pad Right: Next Calibration Pose
        if (gamepad1.dpad_right && !lastDRight) {
            currentPoseIndex = (currentPoseIndex + 1) % poses.length;
            driveToCurrentPose();
        }

        // D-Pad Left: Previous Calibration Pose
        if (gamepad1.dpad_left && !lastDLeft) {
            currentPoseIndex = (currentPoseIndex - 1 + poses.length) % poses.length;
            driveToCurrentPose();
        }

        // D-Pad Up / Down: Nudge Flywheel Speed at Current Pose (±25 ticks/s)
        if (gamepad1.dpad_up && !lastDUp) {
            speeds[currentPoseIndex] += 25;
            VelocityCompensationCalculator.rebuildInterpolators();
            statusStr = String.format(Locale.US, "Increased pose %d speed to %.0f ticks/s (%.0f RPM)",
                    currentPoseIndex + 1, speeds[currentPoseIndex], (speeds[currentPoseIndex] / 28.0) * 60.0);
        }
        if (gamepad1.dpad_down && !lastDDown) {
            speeds[currentPoseIndex] = Math.max(800, speeds[currentPoseIndex] - 25);
            VelocityCompensationCalculator.rebuildInterpolators();
            statusStr = String.format(Locale.US, "Decreased pose %d speed to %.0f ticks/s (%.0f RPM)",
                    currentPoseIndex + 1, speeds[currentPoseIndex], (speeds[currentPoseIndex] / 28.0) * 60.0);
        }

        // Y Button: Save & Rebuild Curve
        if (gamepad1.y && !lastY) {
            VelocityCompensationCalculator.rebuildInterpolators();
            statusStr = "Rebuilt velocity interpolation curve!";
            gamepad1.rumble(500);
        }

        // Right Trigger / X: Fire Test Burst
        if ((gamepad1.right_trigger > 0.3 || gamepad1.x) && robot.scoring != null) {
            schedule(robot.scoring.fireBurstCommand());
        }

        lastDRight = gamepad1.dpad_right;
        lastDLeft = gamepad1.dpad_left;
        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;
        lastY = gamepad1.y;

        // Telemetry
        Pose targetPose = poses[currentPoseIndex];
        double currentSpeedTicks = speeds[currentPoseIndex];
        double currentRps = currentSpeedTicks / 28.0;
        double currentRpm = currentRps * 60.0;

        telemetry.addLine("=== FLYWHEEL DISTANCE & POSE CALIBRATOR ===");
        telemetry.addData("Pose Progress", "%d / %d", currentPoseIndex + 1, poses.length);
        telemetry.addData("Target Pose", "X: %.2f, Y: %.2f, Heading: %.1f°", targetPose.x(), targetPose.y(), Math.toDegrees(targetPose.heading()));
        telemetry.addData("Current Speed", "%.0f ticks/s (%.1f RPS / %.0f RPM)", currentSpeedTicks, currentRps, currentRpm);
        telemetry.addData("Status", statusStr);

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("D-Pad Right / Left: Drive to Next / Prev Calibration Pose");
        telemetry.addLine("D-Pad Up / Down: Adjust Speed ±25 ticks/s (~50 RPM)");
        telemetry.addLine("Right Trigger / X: Fire Test Burst Shot");
        telemetry.addLine("Y: Save & Rebuild Speed Curve");

        telemetry.update();
    }

    private void driveToCurrentPose() {
        Pose currentRobotPose = robot.drivetrain.getPose();
        Pose targetPose = VelocityCompensationCalculator.tablePositions[currentPoseIndex];

        Path drivePath = line(currentRobotPose, targetPose).constant(targetPose);
        robot.drivetrain.follower.follow(drivePath);

        statusStr = String.format(Locale.US, "Driving to Pose %d: (%.1f, %.1f)...",
                currentPoseIndex + 1, targetPose.x(), targetPose.y());
    }
}
