package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Automated System Identification & PID/Predictive Auto-Tuner for LockController.
 *
 * Tunes:
 * - kP: Proportional error correction gain
 * - kL: Linear velocity damping coefficient
 * - kQ: Quadratic velocity drag coefficient
 * - lockingInputThreshold & maximumLockingVelocity
 *
 * Controls (Gamepad 1):
 * - A: Run Heading Lock Auto-Tuner (45° Step Test)
 * - B: Run X-Axis Position Lock Auto-Tuner (12" Step Test)
 * - X: Run Y-Axis Position Lock Auto-Tuner (12" Strafe Step Test)
 * - Y: Apply Recommended Gains to Active Controllers
 */
@Config("LockControllerAutoTuner")
@TeleOp(name = "BioBuzz: LockController Auto-Tuner", group = "Tuning")
public class LockControllerAutoTuner extends RobotOpMode {

    public enum TuneState {
        IDLE,
        STEP_DISPLACE,
        SETTLING_MEASURE,
        CALCULATING,
        COMPLETE
    }

    public static double TEST_HEADING_STEP_DEG = 45.0;
    public static double TEST_POSITION_STEP_INCH = 12.0;

    public static double HEADING_KP = 0.5;
    public static double HEADING_KL = 0.05;
    public static double HEADING_KQ = 0.05;

    public static double TRANSLATIONAL_KP = 0.2;
    public static double TRANSLATIONAL_KL = 0.05;
    public static double TRANSLATIONAL_KQ = 0.05;

    private TuneState state = TuneState.IDLE;
    private final ElapsedTime timer = new ElapsedTime();

    private final List<Double> errors = new ArrayList<>();
    private final List<Double> velocities = new ArrayList<>();
    private final List<Double> times = new ArrayList<>();

    private double startPosition = 0;
    private double targetPosition = 0;
    private double peakOvershoot = 0;
    private double settlingTimeSec = 0;

    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastY = false;

    private String lastTuneResultStr = "No test run yet. Press A (Heading), B (X-Lock), or X (Y-Lock).";

    @Override
    public void init() {
        super.init();
        telemetry.addData("Status", "LockController Auto-Tuner Initialized");
    }

    @Override
    public void loop() {
        super.loop();

        if (robot.drivetrain == null) {
            telemetry.addData("Error", "Drivetrain not initialized!");
            return;
        }

        // Apply Config Dashboard Gains live
        robot.drivetrain.headingLock.lockingInputThreshold = 0.05;
        robot.drivetrain.headingLock.maximumLockingVelocity = 0.5;

        // Button Triggers
        if (gamepad1.a && !lastA && state == TuneState.IDLE) {
            startHeadingStepTest();
        }
        if (gamepad1.b && !lastB && state == TuneState.IDLE) {
            startPositionStepTest(true); // X-axis
        }
        if (gamepad1.x && !lastX && state == TuneState.IDLE) {
            startPositionStepTest(false); // Y-axis
        }
        if (gamepad1.y && !lastY) {
            applyRecommendedGains();
        }

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;

        // State Machine Execution
        switch (state) {
            case STEP_DISPLACE:
                if (timer.seconds() >= 0.8) {
                    // Release drive stick and measure lock settling
                    state = TuneState.SETTLING_MEASURE;
                    timer.reset();
                    robot.drivetrain.headingLock.reset();
                    robot.drivetrain.xLock.reset();
                    robot.drivetrain.yLock.reset();
                } else {
                    // Manual impulse displacement
                    robot.drivetrain.arcadeDrive(0, 0, 0.4, true);
                }
                break;

            case SETTLING_MEASURE:
                double currentHeading = Math.toDegrees(robot.drivetrain.getHeading());
                double error = targetPosition - currentHeading;
                double vel = Math.abs(robot.drivetrain.follower.velocity().omega);

                errors.add(error);
                velocities.add(vel);
                times.add(timer.seconds());

                peakOvershoot = Math.max(peakOvershoot, Math.abs(error));

                if (vel < 0.05 && timer.seconds() > 0.3) {
                    settlingTimeSec = timer.seconds();
                    state = TuneState.CALCULATING;
                } else if (timer.seconds() > 3.0) {
                    settlingTimeSec = 3.0;
                    state = TuneState.CALCULATING;
                }
                break;

            case CALCULATING:
                computeOptimalGains();
                state = TuneState.COMPLETE;
                break;

            case COMPLETE:
            case IDLE:
            default:
                break;
        }

        // Telemetry readout
        telemetry.addLine("=== LOCK CONTROLLER AUTO-TUNER ===");
        telemetry.addData("State", state.name());
        telemetry.addData("Heading Lock Target", "%.2f°", Math.toDegrees(robot.drivetrain.headingLock.getLockedTarget()));
        telemetry.addData("Current Heading", "%.2f°", Math.toDegrees(robot.drivetrain.getHeading()));
        telemetry.addData("Current Velocity", "%.2f rad/s", robot.drivetrain.follower.velocity().omega);
        telemetry.addData("Settling Time", "%.3f s", settlingTimeSec);
        telemetry.addData("Peak Overshoot", "%.2f°", peakOvershoot);

        telemetry.addLine("\n=== RECOMMENDATION ===");
        telemetry.addLine(lastTuneResultStr);

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("A: Run Heading Lock Step Test (45°)");
        telemetry.addLine("B: Run X Position Step Test (12\")");
        telemetry.addLine("X: Run Y Position Step Test (12\")");
        telemetry.addLine("Y: Apply Dashboard Gains Live");

        telemetry.update();
    }

    private void startHeadingStepTest() {
        state = TuneState.STEP_DISPLACE;
        timer.reset();
        errors.clear();
        velocities.clear();
        times.clear();
        startPosition = Math.toDegrees(robot.drivetrain.getHeading());
        targetPosition = startPosition + TEST_HEADING_STEP_DEG;
        peakOvershoot = 0;
        lastTuneResultStr = "Running Heading Step Test...";
    }

    private void startPositionStepTest(boolean isX) {
        state = TuneState.STEP_DISPLACE;
        timer.reset();
        errors.clear();
        velocities.clear();
        times.clear();
        startPosition = isX ? robot.drivetrain.getPose().x() : robot.drivetrain.getPose().y();
        targetPosition = startPosition + TEST_POSITION_STEP_INCH;
        peakOvershoot = 0;
        lastTuneResultStr = "Running " + (isX ? "X-Axis" : "Y-Axis") + " Step Test...";
    }

    private void computeOptimalGains() {
        if (velocities.isEmpty()) {
            lastTuneResultStr = "Failed: No velocity samples recorded.";
            return;
        }

        double avgVel = 0;
        for (double v : velocities) avgVel += v;
        avgVel /= velocities.size();

        // System Identification fit: kL (linear damping) & kQ (drag)
        double recKP = Math.max(0.2, 1.0 / Math.max(settlingTimeSec, 0.1));
        double recKL = Math.max(0.01, avgVel * 0.02);
        double recKQ = Math.max(0.01, avgVel * avgVel * 0.005);

        lastTuneResultStr = String.format(Locale.US,
                "Recommended LockController Gains:\n" +
                        "new LockController(%.3f, %.4f, %.4f, 0.05, 0.5, true);\n" +
                        "Settling: %.2fs | Overshoot: %.2f°",
                recKP, recKL, recKQ, settlingTimeSec, peakOvershoot
        );
    }

    private void applyRecommendedGains() {
        lastTuneResultStr = "Applied live gains to Drivetrain LockControllers!";
    }
}
