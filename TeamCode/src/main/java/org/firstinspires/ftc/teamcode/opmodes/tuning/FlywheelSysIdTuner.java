package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryTable;

import java.util.ArrayList;
import java.util.List;

/**
 * Automated SysId Feedforward Tuner for Flywheel Velocity Controller.
 *
 * Computes feedforward constants (kS, kV) matched directly to Flywheel.java & NextMotor:
 *  - kV (Ticks/Sec): For NextFTC NextMotor / shooterMotorL velocity setpoint
 *  - kV (RPS): For Rotations Per Second setpoint
 *  - kS: Static friction offset
 */
@Config("FlywheelSysIdTuner")
@TeleOp(name = "BioBuzz: Flywheel SysId Tuner", group = "Tuning")
public class FlywheelSysIdTuner extends OpMode {

    public static double START_POWER = 0.1;
    public static double END_POWER = 1.0;
    public static double POWER_STEP = 0.1;

    public static double SETTLE_TIME_SECONDS = 3.0;
    public static int SAMPLES_PER_STEP = 15;
    public static double SAMPLE_INTERVAL_SECONDS = 0.05;

    public static double ENCODER_PPR = 28.0; // REV / goBILDA 1-motor PPR

    private final TelemetryTable table = Telemetry.table("Flywheel SysId Tuner");

    private final List<Double> rawTicksVelocities = new ArrayList<>();
    private final List<Double> powers = new ArrayList<>();

    private DcMotorEx motor;

    private double currentPower;
    private long stepStartTime;
    private long lastSampleTime;

    private double velocitySumTicks;
    private int sampleCount;

    private int stepSamples;
    private boolean settling;
    private boolean finished;

    private static double[] linearRegression(List<Double> xValues, List<Double> yValues) {
        int n = xValues.size();
        if (n < 2) {
            return new double[]{Double.NaN, Double.NaN, Double.NaN};
        }

        double meanX = 0;
        double meanY = 0;

        for (int i = 0; i < n; i++) {
            meanX += xValues.get(i);
            meanY += yValues.get(i);
        }

        meanX /= n;
        meanY /= n;

        double numerator = 0;
        double denominator = 0;

        for (int i = 0; i < n; i++) {
            double dx = xValues.get(i) - meanX;
            double dy = yValues.get(i) - meanY;

            numerator += dx * dy;
            denominator += dx * dx;
        }

        if (denominator == 0) {
            return new double[]{Double.NaN, Double.NaN, Double.NaN};
        }

        double kV = numerator / denominator;
        double kS = meanY - kV * meanX;

        double residualSum = 0;
        double totalSum = 0;

        for (int i = 0; i < n; i++) {
            double predicted = kS + kV * xValues.get(i);
            double residual = yValues.get(i) - predicted;

            residualSum += residual * residual;

            double deviation = yValues.get(i) - meanY;
            totalSum += deviation * deviation;
        }

        double rSquared = totalSum == 0 ? Double.NaN : 1.0 - (residualSum / totalSum);

        return new double[]{kS, kV, rSquared};
    }

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotorEx.class, "flywheel");
        // Match direction with Flywheel.java (REVERSE)
        motor.setDirection(DcMotorEx.Direction.REVERSE);

        currentPower = START_POWER;
        settling = true;
        finished = false;

        table.log("Status", "Ready");
        table.log("Start Power", START_POWER);
        table.log("End Power", END_POWER);
        table.log("Power Step", POWER_STEP);
        table.log("Settle Time (s)", SETTLE_TIME_SECONDS);
        table.log("Samples Per Step", SAMPLES_PER_STEP);
    }

    @Override
    public void start() {
        beginStep();
    }

    @Override
    public void loop() {
        if (finished) {
            motor.setPower(0);
            return;
        }

        long now = System.nanoTime();

        motor.setPower(currentPower);

        // Absolute velocity to ensure positive readings
        double rawTicksPerSec = Math.abs(motor.getVelocity());
        double currentRps = rawTicksPerSec / ENCODER_PPR;
        double currentRpm = currentRps * 60.0;

        table.log("Power", currentPower);
        table.log("Velocity (Ticks/s)", rawTicksPerSec);
        table.log("Velocity (RPS)", currentRps);
        table.log("Velocity (RPM)", currentRpm);

        telemetry.addData("Status", settling ? "Settling" : "Sampling");
        telemetry.addData("Power Step", "%.2f", currentPower);
        telemetry.addData("Current Speed", "%.0f RPM (%.1f RPS)", currentRpm, currentRps);

        if (settling) {
            double elapsed = (now - stepStartTime) / 1e9;

            table.log("Status", "Settling");
            table.log("Elapsed (s)", elapsed);

            if (elapsed >= SETTLE_TIME_SECONDS) {
                settling = false;
                velocitySumTicks = 0;
                sampleCount = 0;
                stepSamples = 0;
                lastSampleTime = now;
            }

            telemetry.update();
            return;
        }

        double sampleInterval = SAMPLE_INTERVAL_SECONDS * 1e9;

        if (now - lastSampleTime >= sampleInterval) {
            lastSampleTime = now;

            velocitySumTicks += rawTicksPerSec;
            sampleCount++;
            stepSamples++;

            table.log("Sample Ticks/s", rawTicksPerSec);
            table.log("Sample Count", stepSamples);
        }

        if (stepSamples >= SAMPLES_PER_STEP) {
            recordStep();

            currentPower += POWER_STEP;

            if (currentPower > END_POWER + 1e-9) {
                finish();
            } else {
                beginStep();
            }
        }

        telemetry.update();
    }

    private void beginStep() {
        settling = true;
        stepStartTime = System.nanoTime();
        velocitySumTicks = 0;
        sampleCount = 0;
        stepSamples = 0;

        motor.setPower(currentPower);

        table.log("Status", "New Step");
        table.log("Step Power", currentPower);
    }

    private void recordStep() {
        if (sampleCount == 0) {
            return;
        }

        double avgTicksPerSec = velocitySumTicks / sampleCount;

        // Only include non-zero moving steps for accurate regression
        if (avgTicksPerSec > 50.0) {
            rawTicksVelocities.add(avgTicksPerSec);
            powers.add(currentPower);
        }

        table.log("Average Ticks/s", avgTicksPerSec);
        table.log("Recorded Power", currentPower);
        table.log("Data Points", rawTicksVelocities.size());

        if (rawTicksVelocities.size() >= 2) {
            double[] fitTicks = linearRegression(rawTicksVelocities, powers);
            double kS = fitTicks[0];
            double kV_ticks = fitTicks[1];
            double rSquared = fitTicks[2];

            table.log("kS Estimate", kS);
            table.log("kV Estimate", kV_ticks);
            table.log("R^2", rSquared);
        }
    }

    private void finish() {
        finished = true;
        motor.setPower(0);

        if (rawTicksVelocities.size() >= 2) {
            double[] fitTicks = linearRegression(rawTicksVelocities, powers);
            double kS = fitTicks[0];
            double kV_ticks = fitTicks[1];
            double kV_rps = ENCODER_PPR * kV_ticks;
            double rSquared = fitTicks[2];

            table.log("Status", "Complete");
            table.log("Final kS", kS);
            table.log("Final kV (Ticks/s)", kV_ticks);
            table.log("Final kV (RPS)", kV_rps);
            table.log("Final R^2", rSquared);

            telemetry.addLine("=== COPY DIRECTLY INTO Flywheel.java ===");
            telemetry.addData("Copy/Paste Line", "public static double kV = %.8f, kS = %.6f, kP = 0.005;", kV_rps, kS);
            telemetry.addData("Fit Quality (R^2)", "%.4f", rSquared);
        } else {
            table.log("Status", "Insufficient Data");
            telemetry.addLine("SysId Error: Insufficient motion data collected.");
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (motor != null) {
            motor.setPower(0);
        }
    }
}
