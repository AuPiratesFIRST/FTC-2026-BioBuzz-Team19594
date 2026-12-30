package org.firstinspires.ftc.teamcode.subsystems.turret;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.controllers.Controller;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.math.MathHelpers;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.util.VelocityCompensationCalculator;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;

/**
 * Motor-Driven Turret Subsystem (537.7 PPR Motor with PID position control).
 */
public final class Turret implements Mechanism {

    public enum Mode {
        DISABLED,
        AUTO_AIM,
        MANUAL_ANGLE,
        MANUAL_POWER,
        CENTER
    }

    public static double kP = 0.035;
    public static double kD = 0.001;
    public static double kI = 0.0;
    public static double iZone = 2.0;
    public static double maxPower = 1.0; // Max power limit (1.0 = 100% full power)
    public static double incrementDegrees = 2.5;

    public static double MIN_TURRET_ANGLE_DEG = -179.0;
    public static double MAX_TURRET_ANGLE_DEG = 270;

    public static final double COUNTS_PER_REV = 537.7; // 537.7 PPR Output Shaft (goBILDA 5202/5203 19.2:1)

    private final Controller controller = Controller.proportional(() -> kP)
            .plus(Controller.derivative(() -> kD))
            .plus(Controller.integral(() -> kI, () -> iZone, () -> 1.0, () -> Double.POSITIVE_INFINITY));
    public final NextMotor motor;

    private Mode mode = Mode.DISABLED; // Default to DISABLED so turret stays stationary during init!
    private double targetDegrees = 0;
    public static double turretOffsetRad = 0;
    private static double transferAngleDegrees = 0;
    private double manualPower = 0;

    public Turret() {
        this("turret");
    }

    public static void setTransferAngle(double angleDeg) {
        transferAngleDegrees = angleDeg;
    }

    public void usePreviousStartingAngle() {
        setAngleDegrees(transferAngleDegrees);
    }

    public Turret(Robot robot) {
        this("turret");
    }

    public Turret(String motorName) {
        this.motor = new NextMotor(motorName);
        if (this.motor != null) {
            this.motor.setDirection(NextMotor.Direction.FORWARD);
            this.motor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
            this.motor.setAnglePerCount(Units.Rotations.of(1.0 / COUNTS_PER_REV));
        }
    }

    public Turret(NextMotor motor) {
        this.motor = motor;
        if (this.motor != null) {
            this.motor.setDirection(NextMotor.Direction.FORWARD);
            this.motor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
            this.motor.setAnglePerCount(Units.Rotations.of(1.0 / COUNTS_PER_REV));
        }
    }

    public Mode getMode() {
        return mode;
    }

    public void setMode(Mode mode) {
        this.mode = mode;
    }

    public void toggle() {
        if (mode == Mode.DISABLED) {
            setMode(Mode.AUTO_AIM);
        } else {
            setMode(Mode.DISABLED);
        }
    }

    public Command setModeCommand(Mode mode) {
        return instant(() -> setMode(mode));
    }

    public double getRawAngleDegrees() {
        if (motor == null) return 0;
        try {
            return motor.getEncoderPosition().into(Units.Rotations) * 360.0;
        } catch (Throwable ignored) {
            return 0;
        }
    }

    public double getDegreesPerSecond() {
        if (motor == null) return 0;
        try {
            return motor.getEncoderVelocity().into(Units.RotationsPerSecond) * 360.0;
        } catch (Throwable ignored) {
            return 0;
        }
    }

    public double getCurrentAmps() {
        if (motor == null) return 0;
        try {
            return motor.getCurrent().into(Units.Amperes);
        } catch (Throwable ignored) {
            return 0;
        }
    }

    public double getAngleDegrees() {
        return getRawAngleDegrees() + Math.toDegrees(turretOffsetRad);
    }

    public void setAngleDegrees(double deg) {
        turretOffsetRad = Math.toRadians(deg - getRawAngleDegrees());
    }

    public double getCurrentAngle() {
        return Math.toRadians(getAngleDegrees());
    }

    public double getTargetAngle() {
        return Math.toRadians(targetDegrees);
    }

    public double getTargetDegrees() {
        return targetDegrees;
    }

    public void setTargetDegrees(double targetDeg) {
        setMode(Mode.MANUAL_ANGLE);
        targetDeg = MathHelpers.wrapAngleDegrees(targetDeg);
        if (targetDeg > MAX_TURRET_ANGLE_DEG) {
            targetDeg -= 360.0;
        } else if (targetDeg < MIN_TURRET_ANGLE_DEG) {
            targetDeg += 360.0;
        }
        this.targetDegrees = Range.clip(targetDeg, MIN_TURRET_ANGLE_DEG, MAX_TURRET_ANGLE_DEG);
    }

    public void setTurretAngle(double angleRad) {
        setMode(Mode.MANUAL_ANGLE);
        this.targetDegrees = Range.clip(Math.toDegrees(angleRad), MIN_TURRET_ANGLE_DEG, MAX_TURRET_ANGLE_DEG);
    }

    public Command setTurretAngleCommand(double angleRad) {
        return instant(() -> setTurretAngle(angleRad));
    }

    public void moveLeft() {
        setTargetDegrees(getAngleDegrees() - incrementDegrees);
    }

    public void moveRight() {
        setTargetDegrees(getAngleDegrees() + incrementDegrees);
    }

    public void setManualPower(double power) {
        setMode(Mode.MANUAL_POWER);
        this.manualPower = Range.clip(power, -1.0, 1.0);
        if (motor != null) {
            try {
                motor.setThrottle(this.manualPower);
            } catch (Throwable ignored) {}
        }
    }

    public double getTurretOffsetRad() {
        return turretOffsetRad;
    }

    public void adjustOffset(double deltaRad) {
        turretOffsetRad += deltaRad;
    }

    public boolean isAutoAimEnabled() {
        return mode == Mode.AUTO_AIM;
    }

    public void setAutoAimEnabled(boolean enabled) {
        setMode(enabled ? Mode.AUTO_AIM : Mode.MANUAL_ANGLE);
    }

    private void runPidToTarget() {
        double current = getAngleDegrees();
        double error = targetDegrees - current;
        double output = controller.calculate(targetDegrees, error);
        try {
            motor.setThrottle(Range.clip(output, -maxPower, maxPower));
        } catch (Throwable ignored) {}
    }

    public Command command() {
        return com.pedropathing.ivy.commands.Commands.infinite(this::periodic);
    }

    @Override
    public void periodic() {
        if (motor == null) return;
        transferAngleDegrees = getAngleDegrees();

        switch (mode) {
            case AUTO_AIM:
                double autoAimRad = VelocityCompensationCalculator.getTurretAngle();
                double targetDeg = Math.toDegrees(autoAimRad) + Math.toDegrees(turretOffsetRad);
                targetDeg = MathHelpers.wrapAngleDegrees(targetDeg);
                if (targetDeg > MAX_TURRET_ANGLE_DEG) {
                    targetDeg -= 360.0;
                } else if (targetDeg < MIN_TURRET_ANGLE_DEG) {
                    targetDeg += 360.0;
                }
                targetDegrees = Range.clip(targetDeg, MIN_TURRET_ANGLE_DEG, MAX_TURRET_ANGLE_DEG);
                runPidToTarget();
                break;

            case CENTER:
                targetDegrees = Range.clip(Math.toDegrees(turretOffsetRad), MIN_TURRET_ANGLE_DEG, MAX_TURRET_ANGLE_DEG);
                runPidToTarget();
                break;

            case MANUAL_ANGLE:
                targetDegrees = Range.clip(targetDegrees, MIN_TURRET_ANGLE_DEG, MAX_TURRET_ANGLE_DEG);
                runPidToTarget();
                break;

            case MANUAL_POWER:
                try {
                    motor.setThrottle(Range.clip(manualPower, -1.0, 1.0));
                } catch (Throwable ignored) {}
                break;

            case DISABLED:
                try {
                    motor.setThrottle(0);
                } catch (Throwable ignored) {}
                break;
        }

        // Transmit power commands to Control Hub port
        try {
            motor.update();
        } catch (Throwable ignored) {}
    }
}
