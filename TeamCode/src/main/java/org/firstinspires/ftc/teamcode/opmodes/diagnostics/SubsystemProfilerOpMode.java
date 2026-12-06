package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

import java.util.Locale;

/**
 * Real-Time Subsystem Loop Profiler & Performance Benchmark OpMode.
 *
 * Measures precise execution duration (microseconds & milliseconds) for every subsystem
 * on every loop frame to identify hardware/software bottlenecks:
 * 1. Bulk Cache Clearing Time
 * 2. Drivetrain / PedroPathing Localizer Update Time
 * 3. DualSensorIntake Subsystem Execution Time (Color Sensor + Digital Laser + Hood Servo)
 * 4. Flywheel Launcher Update Time
 * 5. Turret PID Update Time
 * 6. Vision Pipeline Frame Time
 */
@TeleOp(name = "Test: Subsystem Loop Profiler", group = "Diagnostics")
public class SubsystemProfilerOpMode extends RobotOpMode {

    private final ElapsedTime frameTimer = new ElapsedTime();
    private final ElapsedTime subTimer = new ElapsedTime();

    // Duration tracking in microseconds
    private double dtBulkCacheUs = 0;
    private double dtDrivetrainUs = 0;
    private double dtDualSensorIntakeUs = 0;
    private double dtFlywheelUs = 0;
    private double dtTurretUs = 0;
    private double dtVisionUs = 0;
    private double dtTotalLoopMs = 0;

    // Moving average tracking for smooth readout
    private double avgBulkCacheUs = 0;
    private double avgDrivetrainUs = 0;
    private double avgDualSensorIntakeUs = 0;
    private double avgFlywheelUs = 0;
    private double avgTurretUs = 0;
    private double avgVisionUs = 0;
    private double avgTotalLoopMs = 0;
    private double currentHz = 0;

    private long totalFrames = 0;

    @Override
    public void init() {
        super.init();
        telemetry.addData("Status", "Subsystem Loop Profiler Initialized");
    }

    @Override
    public void start() {
        frameTimer.reset();
        totalFrames = 0;
    }

    @Override
    public void loop() {
        double frameStartNs = System.nanoTime();

        // 1. Measure LynxModule Bulk Cache Clear
        subTimer.reset();
        if (robot != null) {
            robot.clearBulkCache();
        }
        dtBulkCacheUs = subTimer.nanoseconds() / 1000.0;

        // 2. Measure Drivetrain / PedroPathing Update
        subTimer.reset();
        if (robot != null && robot.drivetrain != null && robot.drivetrain.follower != null) {
            robot.drivetrain.follower.update();
        }
        dtDrivetrainUs = subTimer.nanoseconds() / 1000.0;

        // 3. Measure Dual Sensor Intake Subsystem
        subTimer.reset();
        if (robot != null && robot.dualSensorIntake != null) {
            boolean intakeActive = robot.intake != null && (!robot.intake.lower.isOff() || !robot.intake.upper.isOff());
            robot.dualSensorIntake.update(intakeActive);
        }
        dtDualSensorIntakeUs = subTimer.nanoseconds() / 1000.0;

        // 4. Measure Flywheel Subsystem
        subTimer.reset();
        if (robot != null && robot.flywheel != null) {
            robot.flywheel.periodic();
        }
        dtFlywheelUs = subTimer.nanoseconds() / 1000.0;

        // 5. Measure Turret Subsystem
        subTimer.reset();
        if (robot != null && robot.turret != null) {
            robot.turret.periodic();
        }
        dtTurretUs = subTimer.nanoseconds() / 1000.0;

        // 6. Measure Vision Pipeline Query
        subTimer.reset();
        if (robot != null && robot.vision != null) {
            robot.vision.getBestTarget();
        }
        dtVisionUs = subTimer.nanoseconds() / 1000.0;

        // Calculate total frame time
        double frameEndNs = System.nanoTime();
        dtTotalLoopMs = (frameEndNs - frameStartNs) / 1e6;
        totalFrames++;

        // Exponential moving average smoothing (alpha = 0.08)
        avgBulkCacheUs = smooth(avgBulkCacheUs, dtBulkCacheUs);
        avgDrivetrainUs = smooth(avgDrivetrainUs, dtDrivetrainUs);
        avgDualSensorIntakeUs = smooth(avgDualSensorIntakeUs, dtDualSensorIntakeUs);
        avgFlywheelUs = smooth(avgFlywheelUs, dtFlywheelUs);
        avgTurretUs = smooth(avgTurretUs, dtTurretUs);
        avgVisionUs = smooth(avgVisionUs, dtVisionUs);
        avgTotalLoopMs = smooth(avgTotalLoopMs, dtTotalLoopMs);

        currentHz = (avgTotalLoopMs > 0) ? (1000.0 / avgTotalLoopMs) : 0;

        // Manual Arcade Drive Controls on Gamepad 1
        if (robot != null && robot.drivetrain != null) {
            robot.drivetrain.arcadeDrive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    true
            );
        }

        // Telemetry Profiling Readout
        telemetry.addLine("=== REAL-TIME SUBSYSTEM LOOP PROFILER ===");
        telemetry.addData("Loop Frequency", "%.1f Hz", currentHz);
        telemetry.addData("Total Loop Frame Duration", "%.2f ms", avgTotalLoopMs);
        telemetry.addData("Total Frames Benchmarked", totalFrames);

        telemetry.addLine("\n=== SUBSYSTEM EXECUTION DURATION (µs) ===");
        telemetry.addData("1. Lynx Bulk Cache Clear", "%.1f µs (%.3f ms)", avgBulkCacheUs, avgBulkCacheUs / 1000.0);
        telemetry.addData("2. Drivetrain / Pedro Follower", "%.1f µs (%.3f ms)", avgDrivetrainUs, avgDrivetrainUs / 1000.0);
        telemetry.addData("3. DualSensorIntake Subsystem", "%.1f µs (%.3f ms)", avgDualSensorIntakeUs, avgDualSensorIntakeUs / 1000.0);
        telemetry.addData("4. Flywheel Velocity Loop", "%.1f µs (%.3f ms)", avgFlywheelUs, avgFlywheelUs / 1000.0);
        telemetry.addData("5. Turret PID Loop", "%.1f µs (%.3f ms)", avgTurretUs, avgTurretUs / 1000.0);
        telemetry.addData("6. Vision Pipeline Query", "%.1f µs (%.3f ms)", avgVisionUs, avgVisionUs / 1000.0);

        // Highlight Bottleneck
        String bottleneck = findBottleneck();
        telemetry.addLine("\n=== PERFORMANCE DIAGNOSTIC ===");
        telemetry.addData("Largest Loop Bottleneck", bottleneck);

        telemetry.update();
    }

    private static double smooth(double currentAvg, double newValue) {
        return (currentAvg == 0.0) ? newValue : (currentAvg * 0.92 + newValue * 0.08);
    }

    private String findBottleneck() {
        double maxUs = Math.max(avgDrivetrainUs, Math.max(avgDualSensorIntakeUs, Math.max(avgFlywheelUs, avgTurretUs)));
        if (maxUs == avgDrivetrainUs) return String.format(Locale.US, "Drivetrain Follower (%.1f µs)", avgDrivetrainUs);
        if (maxUs == avgDualSensorIntakeUs) return String.format(Locale.US, "DualSensorIntake Subsystem (%.1f µs)", avgDualSensorIntakeUs);
        if (maxUs == avgFlywheelUs) return String.format(Locale.US, "Flywheel Subsystem (%.1f µs)", avgFlywheelUs);
        return String.format(Locale.US, "Turret Subsystem (%.1f µs)", avgTurretUs);
    }
}
