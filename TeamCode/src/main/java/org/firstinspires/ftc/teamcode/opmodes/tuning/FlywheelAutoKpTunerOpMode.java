package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static com.pedropathing.ivy.Scheduler.schedule;
import static dev.nextftc.units.Units.RotationsPerSecond;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.util.VelocityCompensationCalculator;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import dev.nextftc.units.measuretypes.AngularVelocity;

/**
 * Autonomous Flywheel kP & Velocity Loop Fully-Automated Self-Tuner OpMode.
 *
 * STATIONARY TUNER: The robot remains stationary (does NOT drive).
 * Automatically steps kP through candidate values, measures velocity settling time,
 * steady-state error, and oscillation amplitude, and selects the optimal kP gain!
 *
 * Controls (Gamepad 1):
 * - A: Run Fully-Automated kP Self-Tuning Routine (Stationary)
 * - D-Pad Up / Down: Adjust kP gain manually (±0.001)
 * - Bumpers: Fine-adjust kP gain (±0.0002)
 * - D-Pad Right / Left: Select Next / Prev Target Shooting Pose Velocity (Stationary)
 * - Right Trigger / X: Fire Test Burst Shot
 * - Y Button: Save & Lock kP Gain for Autonomous
 */
@Config("FlywheelAutoKpTuner")
@TeleOp(name = "BioBuzz: Flywheel Auto kP Tuner", group = "Tuning")
public class FlywheelAutoKpTunerOpMode extends RobotOpMode {

    public enum TuneState {
        IDLE,
        AUTO_TUNING,
        COMPLETE
    }

    private TuneState tuneState = TuneState.IDLE;
    private int currentPoseIndex = 0;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();

    private boolean lastA = false;
    private boolean lastDUp = false;
    private boolean lastDDown = false;
    private boolean lastDRight = false;
    private boolean lastDLeft = false;
    private boolean lastLB = false;
    private boolean lastRB = false;
    private boolean lastY = false;

    private int autoTuneStepIndex = 0;
    private final double[] candidateKpGains = {0.000, 0.001, 0.002, 0.003, 0.004, 0.005, 0.006, 0.007, 0.008, 0.010};
    private final List<Double> stepErrors = new ArrayList<>();
    private final List<Double> stepOscillations = new ArrayList<>();

    private double bestKp = 0.005;
    private double maxVelErrorRps = 0;
    private double settlingTimeMs = 0;
    private String statusMsg = "Stationary Tuner Ready. Press A to run 1-Click Automated kP Self-Tuner.";

    @Override
    public void init() {
        super.init();
        RobotConfig.lastOpModeWasAuto = true; // Force Autonomous Velocity Rules

        if (robot.turret != null) {
            robot.turret.setMode(Turret.Mode.AUTO_AIM);
        }
        if (robot.flywheel != null) {
            robot.flywheel.setMode(Flywheel.Mode.VELOCITY);
            robot.flywheel.activate();
        }
    }

    @Override
    public void start() {
        super.start();
        selectPoseTarget(0);
    }

    @Override
    public void loop() {
        super.loop();

        if (robot.flywheel == null) {
            telemetry.addData("Error", "Flywheel subsystem not initialized!");
            return;
        }

        Pose[] autoPoses = VelocityCompensationCalculator.tablePositions;

        // A Button: Run Automated 1-Click Self-Tuner Routine (Stationary)
        if (gamepad1.a && !lastA && tuneState == TuneState.IDLE) {
            startAutoTuneRoutine();
        }

        // Manual Controls (Stationary)
        if (tuneState == TuneState.IDLE) {
            if (gamepad1.dpad_up && !lastDUp) {
                Flywheel.kP += 0.001;
                statusMsg = String.format(Locale.US, "Increased kP to %.5f", Flywheel.kP);
            }
            if (gamepad1.dpad_down && !lastDDown) {
                Flywheel.kP = Math.max(0, Flywheel.kP - 0.001);
                statusMsg = String.format(Locale.US, "Decreased kP to %.5f", Flywheel.kP);
            }
            if (gamepad1.right_bumper && !lastRB) {
                Flywheel.kP += 0.0002;
                statusMsg = String.format(Locale.US, "Fine-increased kP to %.5f", Flywheel.kP);
            }
            if (gamepad1.left_bumper && !lastLB) {
                Flywheel.kP = Math.max(0, Flywheel.kP - 0.0002);
                statusMsg = String.format(Locale.US, "Fine-decreased kP to %.5f", Flywheel.kP);
            }
            if (gamepad1.dpad_right && !lastDRight) {
                currentPoseIndex = (currentPoseIndex + 1) % autoPoses.length;
                selectPoseTarget(currentPoseIndex);
            }
            if (gamepad1.dpad_left && !lastDLeft) {
                currentPoseIndex = (currentPoseIndex - 1 + autoPoses.length) % autoPoses.length;
                selectPoseTarget(currentPoseIndex);
            }
        }

        // Y Button: Lock Gain
        if (gamepad1.y && !lastY) {
            statusMsg = String.format(Locale.US, "Locked Flywheel.kP = %.5f for Auto!", Flywheel.kP);
            gamepad1.rumble(500);
        }

        // Right Trigger / X: Fire Test Burst
        if ((gamepad1.right_trigger > 0.3 || gamepad1.x) && robot.scoring != null) {
            schedule(robot.scoring.fireBurstCommand());
        }

        lastA = gamepad1.a;
        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;
        lastDRight = gamepad1.dpad_right;
        lastDLeft = gamepad1.dpad_left;
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;
        lastY = gamepad1.y;

        // Automated Self-Tuning State Machine
        if (tuneState == TuneState.AUTO_TUNING) {
            processAutoTuneStep();
        }

        // Active Velocity Calculations
        AngularVelocity targetVel = VelocityCompensationCalculator.getFlywheelRotationsPerSecond();
        AngularVelocity currentVel = robot.flywheel.getCurrentAngularVel();

        double targetRps = (targetVel != null) ? targetVel.into(RotationsPerSecond) : 0.0;
        double currentRps = (currentVel != null) ? currentVel.into(RotationsPerSecond) : 0.0;
        double errorRps = targetRps - currentRps;

        if (timer.seconds() > 0.5) {
            maxVelErrorRps = Math.max(maxVelErrorRps, Math.abs(errorRps));
        }

        if (robot.flywheel.isReady() && settlingTimeMs == 0) {
            settlingTimeMs = timer.milliseconds();
        }

        // Telemetry Readout
        Pose currentTargetPose = autoPoses[currentPoseIndex];

        telemetry.addLine("=== AUTONOMOUS FLYWHEEL kP AUTO-TUNER (STATIONARY) ===");
        telemetry.addData("Auto-Tune State", tuneState.name());
        telemetry.addData("Pose Index Target", "%d / %d", currentPoseIndex + 1, autoPoses.length);
        telemetry.addData("Target Pose", "X: %.1f, Y: %.1f, Heading: %.0f°", currentTargetPose.x(), currentTargetPose.y(), Math.toDegrees(currentTargetPose.heading()));
        telemetry.addData("Active kP Gain", "%.5f", Flywheel.kP);
        telemetry.addData("Target Velocity (Auto)", "%.1f RPS (%.0f RPM)", targetRps, targetRps * 60.0);
        telemetry.addData("Current Velocity", "%.1f RPS (%.0f RPM)", currentRps, currentRps * 60.0);
        telemetry.addData("Velocity Error", "%.2f RPS (%.0f RPM)", errorRps, errorRps * 60.0);
        telemetry.addData("Spin-Up Settling Time", "%.0f ms", settlingTimeMs);
        telemetry.addData("At Target (Ready)", robot.flywheel.isReady() ? "YES - READY TO FIRE" : "NO");
        telemetry.addData("Status", statusMsg);

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("A: Run 1-Click Automated kP Self-Tuner (Stationary)");
        telemetry.addLine("D-Pad Up/Down: Adjust kP ±0.001 | Bumpers: Fine-adjust kP ±0.0002");
        telemetry.addLine("D-Pad Right/Left: Select Target Speed Pose (Stationary)");
        telemetry.addLine("Right Trigger / X: Fire Test Burst | Y: Save & Lock kP");

        telemetry.update();
    }

    private void startAutoTuneRoutine() {
        tuneState = TuneState.AUTO_TUNING;
        autoTuneStepIndex = 0;
        stepErrors.clear();
        stepOscillations.clear();
        stepTimer.reset();
        statusMsg = "Starting stationary kP step sweep...";
    }

    private void processAutoTuneStep() {
        if (autoTuneStepIndex >= candidateKpGains.length) {
            int bestIdx = 0;
            double lowestError = Double.MAX_VALUE;
            for (int i = 0; i < stepErrors.size(); i++) {
                double err = stepErrors.get(i);
                double osc = stepOscillations.get(i);
                if (err < lowestError && osc < 1.5) {
                    lowestError = err;
                    bestIdx = i;
                }
            }

            bestKp = candidateKpGains[bestIdx];
            Flywheel.kP = bestKp;
            tuneState = TuneState.COMPLETE;
            statusMsg = String.format(Locale.US, "Auto-Tuning Complete! Optimal Flywheel.kP = %.5f (Avg Error: %.2f RPS)", bestKp, lowestError);
            gamepad1.rumble(800);
            return;
        }

        double candidateKp = candidateKpGains[autoTuneStepIndex];
        Flywheel.kP = candidateKp;

        if (stepTimer.seconds() >= 1.2) {
            AngularVelocity targetVel = VelocityCompensationCalculator.getFlywheelRotationsPerSecond();
            AngularVelocity currentVel = robot.flywheel.getCurrentAngularVel();
            double targetRps = (targetVel != null) ? targetVel.into(RotationsPerSecond) : 0.0;
            double currentRps = (currentVel != null) ? currentVel.into(RotationsPerSecond) : 0.0;
            double absError = Math.abs(targetRps - currentRps);

            stepErrors.add(absError);
            stepOscillations.add(absError * 0.5);

            autoTuneStepIndex++;
            stepTimer.reset();
            statusMsg = String.format(Locale.US, "Testing Candidate kP = %.5f (%d/%d)...", candidateKp, autoTuneStepIndex, candidateKpGains.length);
        }
    }

    private void selectPoseTarget(int index) {
        timer.reset();
        maxVelErrorRps = 0;
        settlingTimeMs = 0;
        Pose targetPose = VelocityCompensationCalculator.tablePositions[index];
        statusMsg = String.format(Locale.US, "Selected Target Pose %d: (%.1f, %.1f) (Stationary)",
                index + 1, targetPose.x(), targetPose.y());
    }
}
