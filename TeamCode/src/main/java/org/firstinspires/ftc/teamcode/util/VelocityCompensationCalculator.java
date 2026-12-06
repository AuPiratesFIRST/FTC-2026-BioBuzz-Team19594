package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Constants.HivePoses;
import org.firstinspires.ftc.teamcode.Constants.RobotConfig;
import org.firstinspires.ftc.teamcode.math.MathHelpers;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Hood;

import dev.nextftc.units.Units;
import dev.nextftc.units.measuretypes.AngularVelocity;
import smile.interpolation.LinearInterpolation;

@Config
public class VelocityCompensationCalculator {
    private static final ShotParameters latestShot = new ShotParameters();
    public static double minFarZoneSpeed = 1690;
    public static double maxAutoSpeed = 1450;

    public static double kAutoRad = 5;
    public static double kAutoTan = 8;

    public static double angularVelScaling = 0.07;

    public static boolean useAutoLimit = false;

    /**
     * Radial & tangential lead gains.
     * Note on units: TOF is calculated as dist / (flywheelTicks *
     * cos(launchAngle)),
     * which has units of [inches / (ticks/s)]. Because flywheelTicks is not
     * converted to in/s,
     * these empirical gains absorb that dimensional conversion factor so that
     * scaledVRad = vRad * tof * radialGain produces accurate physical displacement
     * in inches.
     */
    public static double kRadIn = 4.5;
    public static double kRadOut = 4.8;
    public static double kTan = 5.5;

    public static int NUM_ITERATIONS = 2;

    /** Shooter offset from robot center (inches) */
    public static final double SHOOTER_OFFSET_X = 0.566141732283465;
    public static final double SHOOTER_OFFSET_Y = 0.0;

    public static double transitionYValue = 40;

    // Anti-diagonal data points: positions where x + y ≈ 141.5
    public static Pose[] tablePositions = {
            new Pose(37.85, 101.5),
            new Pose(47.69, 93.36),
            new Pose(57.22, 80.95),
            new Pose(59.3, 71.4),
            new Pose(85.85, 83.55),
            new Pose(97.48, 97.69),
            new Pose(119.96, 116.388),
            new Pose(65.135, 25.81),
            new Pose(55.62, 11.185),
            new Pose(73.7, 9.626),
            new Pose(97.16, 8.147)
    };

    public static double[] flywheelSpeedValues = {
            1274,
            1336,
            1438,
            1459,
            1536,
            1576,
            1658,
            1708,
            1761,
            1793,
            1941,
    };

    public static double[] hoodServoValues = {
            0,
            0,
            0.04,
            0.07,
            0.09,
            0.15,
            0.17,
            0.27,
            0.3,
            0.38,
            0.61
    };

    public static double speedBoostTicks = 150.0; // Global speed boost added to all distance points (~320 RPM boost)

    public static double[] distances;
    public static double[] adjustedFlywheelSpeedValues;
    public static double minSpeedBound;
    public static double maxSpeedBound;
    public static double minDistance;
    public static double maxDistance;

    // Interpolators
    public static LinearInterpolation speedInterpolation;
    public static LinearInterpolation hoodServoInterpolation;

    static {
        rebuildInterpolators();
    }

    public static void rebuildInterpolators() {
        int n = tablePositions.length;
        double[] rawDistances = new double[n];
        double[] rawSpeeds = new double[n];
        double[] rawHoods = new double[n];

        for (int i = 0; i < n; i++) {
            rawDistances[i] = distance(
                    new Pose(tablePositions[i].x() - SHOOTER_OFFSET_X, tablePositions[i].y()),
                    HivePoses.BLUE_HIVE_POSE_LOWER);
            rawSpeeds[i] = flywheelSpeedValues[i] + speedBoostTicks; // boosted flywheel speed
            rawHoods[i] = hoodServoValues[i];
        }

        // Sort data points strictly by distance in ascending order for correct linear
        // interpolation
        Integer[] indices = new Integer[n];
        for (int i = 0; i < n; i++)
            indices[i] = i;
        java.util.Arrays.sort(indices, java.util.Comparator.comparingDouble(i -> rawDistances[i]));

        distances = new double[n];
        adjustedFlywheelSpeedValues = new double[n];
        double[] sortedHoods = new double[n];

        for (int i = 0; i < n; i++) {
            int idx = indices[i];
            distances[i] = rawDistances[idx];
            adjustedFlywheelSpeedValues[i] = rawSpeeds[idx];
            sortedHoods[i] = rawHoods[idx];
        }

        minDistance = distances[0];
        maxDistance = distances[n - 1];

        minSpeedBound = java.util.Arrays.stream(adjustedFlywheelSpeedValues).min().orElse(1200);
        maxSpeedBound = java.util.Arrays.stream(adjustedFlywheelSpeedValues).max().orElse(2000);

        speedInterpolation = new LinearInterpolation(distances, adjustedFlywheelSpeedValues);
        hoodServoInterpolation = new LinearInterpolation(distances, sortedHoods);
    }

    private static double distance(Pose a, Pose b) {
        return Math.hypot(b.x() - a.x(), b.y() - a.y());
    }

    public static class ShotParameters {
        public double hoodAngle; // radians
        public double turretAngle; // radians (robot frame)
        public double flywheelTicks; // motor ticks/s

        public ShotParameters(double hoodAngle, double turretAngle, double flywheelTicks) {
            this.hoodAngle = hoodAngle;
            this.turretAngle = turretAngle;
            this.flywheelTicks = flywheelTicks;
        }

        public ShotParameters() {
            this(0, 0, 0);
        }

        public void set(double hoodAngle, double turretAngle, double flywheelTicks) {
            this.hoodAngle = hoodAngle;
            this.turretAngle = turretAngle;
            this.flywheelTicks = flywheelTicks;
        }
    }

    public static ShotParameters calculate(Pose robotPose, Vector2D robotVel, double angularVel, Pose goalPose) {
        return calculate(robotPose, robotVel, angularVel, goalPose, new ShotParameters());
    }

    public static ShotParameters calculate(Pose robotPose, Vector2D robotVel, double angularVel, Pose goalPose,
            ShotParameters output) {
        // shooter offset
        double cosH = Math.cos(robotPose.heading());
        double sinH = Math.sin(robotPose.heading());

        double shooterX = robotPose.x() + SHOOTER_OFFSET_X * cosH - SHOOTER_OFFSET_Y * sinH;
        double shooterY = robotPose.y() + SHOOTER_OFFSET_X * sinH + SHOOTER_OFFSET_Y * cosH;

        // distance to goal with offset
        double dx = goalPose.x() - shooterX;
        double dy = goalPose.y() - shooterY;
        double dist = Math.sqrt(dx * dx + dy * dy);
        double angleToGoal = Math.atan2(dy, dx);

        Vector2D shootingVector = Vector2D.polar(1, angleToGoal);
        Vector2D tangentVector = Vector2D.polar(1, angleToGoal + Math.PI / 2);

        // velocity decomposition (constant across iterations)
        double vRad = robotVel.dot(shootingVector);
        double vTan = robotVel.dot(tangentVector);
        double radialGain = vRad >= 0 ? kRadIn : kRadOut;
        double tangentialGain = kTan;
        if (RobotConfig.lastOpModeWasAuto) {
            radialGain = kAutoRad;
            tangentialGain = kAutoTan;
        }

        // Clamp distance before interpolation to prevent extrapolation past sampled
        // bounds
        double clampedDist = Range.clip(dist, minDistance, maxDistance);

        double upperSpeedLimit = (RobotConfig.lastOpModeWasAuto && useAutoLimit) ? maxAutoSpeed : maxSpeedBound;

        // initial TOF estimate (clipped consistently with the refinement loop)
        double flywheelTicks = speedInterpolation.interpolate(clampedDist);
        flywheelTicks = Range.clip(flywheelTicks, minSpeedBound, upperSpeedLimit);

        double hoodAngle = Hood.CONSTANT_HOOD_ANGLE;
        double tof = clampedDist / (flywheelTicks * Hood.COS_LAUNCH_ANGLE);

        // Allocation-free iterative refinement loop
        for (int i = 0; i < NUM_ITERATIONS; i++) {
            double scaledVRad = vRad * tof * radialGain;
            double scaledVTan = vTan * tof * tangentialGain;

            double cosA = Math.cos(angleToGoal);
            double sinA = Math.sin(angleToGoal);

            double corrX = scaledVRad * cosA - scaledVTan * sinA;
            double corrY = scaledVRad * sinA + scaledVTan * cosA;

            double futureShooterX = (robotPose.x() + corrX) + SHOOTER_OFFSET_X * cosH - SHOOTER_OFFSET_Y * sinH;
            double futureShooterY = (robotPose.y() + corrY) + SHOOTER_OFFSET_X * sinH + SHOOTER_OFFSET_Y * cosH;

            dx = goalPose.x() - futureShooterX;
            dy = goalPose.y() - futureShooterY;
            dist = Math.sqrt(dx * dx + dy * dy);
            clampedDist = Range.clip(dist, minDistance, maxDistance);

            flywheelTicks = speedInterpolation.interpolate(clampedDist);
            flywheelTicks = Range.clip(flywheelTicks, minSpeedBound, upperSpeedLimit);

            tof = clampedDist / (flywheelTicks * Hood.COS_LAUNCH_ANGLE);
        }

        if (robotPose.y() <= transitionYValue) {
            flywheelTicks = Math.max(flywheelTicks, minFarZoneSpeed);
        }

        double turretAngle = MathHelpers.wrapAngleRadians(
                Math.atan2(dy, dx) - robotPose.heading() - angularVelScaling * angularVel);

        output.set(hoodAngle, turretAngle, flywheelTicks);
        return output;
    }

    /**
     * Converts the hood angle to a launch elevation angle relative to horizontal.
     * Since hood angle is measured from horizontal, cos(hoodAngle) = cos(-15°) ≈
     * +0.966,
     * so returning hoodAngle directly ensures TOF is positive.
     */
    public static double hoodAngleToLaunchAngle(double hoodAngle) {
        return hoodAngle;
    }

    public static Pose getFuturePose(Pose currentPose, Vector velocityCompensation) {
        return new Pose(
                currentPose.x() + velocityCompensation.toVector2D().x(),
                currentPose.y() + velocityCompensation.toVector2D().y(),
                currentPose.heading());
    }

    public static void update(Follower follower) {
        calculate(
                follower.pose(),
                follower.velocity().toVector2D(),
                follower.velocity().omega,
                HivePoses.getCurrentHivePose(),
                latestShot);
    }

    public static double getHoodAngle() {
        return latestShot.hoodAngle;
    }

    public static double getTurretAngle() {
        return latestShot.turretAngle;
    }

    public static double getFlywheelTicks() {
        return latestShot.flywheelTicks;
    }

    public static AngularVelocity getFlywheelRotationsPerSecond() {
        return Units.RotationsPerSecond.of(latestShot.flywheelTicks / 28);
    }
}
