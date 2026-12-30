package org.firstinspires.ftc.teamcode.subsystems.shooter;

import static com.pedropathing.ivy.commands.Commands.instant;
import static dev.nextftc.units.Units.RadiansPerSecond;
import static dev.nextftc.units.Units.Rotations;
import static dev.nextftc.units.Units.RotationsPerSecond;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.util.VelocityCompensationCalculator;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.measuretypes.AngularVelocity;
import dev.nextftc.units.measuretypes.Current;

public class Flywheel implements Mechanism {
    public enum Mode {
        OFF,
        VELOCITY,
        MANUAL,
        IDLE,
        REVERSE
    }

    private NextMotor shooterMotorL = new NextMotor("flywheel");

    // Latest SysId Tuner Driver Station results (R^2 = 0.9993 fit, max 5400 RPM / 90.0 RPS at 12.9V):
    // kV_RPS = 28 * 0.000358069 = 0.01002594, kS = 0.08591884, kP = 0.00500
    public static double kV = 0.01002594, kS = 0.08591884, kP = 0.00500;

    // Threshold in RPM to avoid constant micro-adjustments/jitter while driving
    public static double rpmDeadband = 50.0; // Changes smaller than 50 RPM will keep previous target

    private AngularVelocity target = RadiansPerSecond.of(0);
    private Mode mode = Mode.VELOCITY;
    private double voltage = 12;

    public Flywheel() {
        shooterMotorL.setDirection(NextMotor.Direction.REVERSE);
        shooterMotorL.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);

        shooterMotorL.getVelocityConstants().setKV(kV);
        shooterMotorL.getVelocityConstants().setKP(kP);
        shooterMotorL.getVelocityConstants().setKS(kS);

        shooterMotorL.setAnglePerCount(Rotations.of(1.0 / 28.0));
    }

    public Flywheel(Robot robot) {
        this();
    }

    public Mode getMode() {
        return mode;
    }

    public void setMode(Mode mode) {
        this.mode = mode;
    }

    public Command setModeCommand(Mode mode) {
        return instant(() -> setMode(mode));
    }

    public AngularVelocity getCurrentAngularVel() {
        try {
            return shooterMotorL.getEncoderVelocity();
        } catch (Throwable e) {
            return RadiansPerSecond.of(0);
        }
    }

    /**
     * Sets target angular velocity with a deadband threshold so minor position noise
     * (< rpmDeadband) doesn't cause unnecessary motor jitter.
     */
    public void setTargetAngularVelocity(AngularVelocity newTarget) {
        if (newTarget == null) return;

        double currentTargetRpm = target.into(RotationsPerSecond) * 60.0;
        double newTargetRpm = newTarget.into(RotationsPerSecond) * 60.0;

        if (Math.abs(newTargetRpm - currentTargetRpm) >= rpmDeadband || currentTargetRpm == 0) {
            this.target = newTarget;
        }
    }

    public void setManualRps(double rps) {
        setMode(Mode.MANUAL);
        setTargetAngularVelocity(RotationsPerSecond.of(rps));
    }

    public AngularVelocity getTargetAngularVelocity() {
        return target;
    }

    public void setPower(AngularVelocity power) {
        try {
            shooterMotorL.setVelocitySetpoint(power);
        } catch (Throwable ignored) {}
    }

    public void deactivate() {
        setMode(Mode.OFF);
        setPower(new AngularVelocity(0, RadiansPerSecond));
    }

    public void activate() {
        setMode(Mode.VELOCITY);
    }

    // Velocity tolerance threshold in RPS (unblocks blocker when actual speed is within ±3.0 RPS / 180 RPM)
    public static double READY_THRESHOLD_RPS = 5.0; // Configurable tolerance: 2.0 to 5.0 RPS

    public boolean isReady() {
        if (mode == Mode.OFF) return false;
        AngularVelocity current = getCurrentAngularVel();
        if (current == null || target == null) return false;
        double currentRps = current.into(RotationsPerSecond);
        double targetRps = target.into(RotationsPerSecond);
        return Math.abs(currentRps - targetRps) <= READY_THRESHOLD_RPS;
    }

    public boolean getActivated() {
        return mode != Mode.OFF;
    }

    public Current getCurrent() {
        return shooterMotorL.getCurrent();
    }

    public void toggle() {
        if (mode == Mode.OFF) {
            setMode(Mode.VELOCITY);
        } else {
            deactivate();
        }
    }

    public void updateVoltage(double voltage) {
        this.voltage = voltage;
    }

    public Command command() {
        return com.pedropathing.ivy.commands.Commands.infinite(this::periodic);
    }

    public static double IDLE_RPM = 500.0; // Standby idle speed (~500 RPM)

    @Override
    public void periodic() {
        switch (mode) {
            case OFF:
                setPower(RadiansPerSecond.of(0));
                break;
            case VELOCITY:
                setTargetAngularVelocity(VelocityCompensationCalculator.getFlywheelRotationsPerSecond());
                setPower(target);
                break;
            case MANUAL:
                setPower(target);
                break;
            case IDLE:
                setTargetAngularVelocity(RotationsPerSecond.of(IDLE_RPM / 60.0));
                setPower(target);
                break;
            case REVERSE:
                setPower(RotationsPerSecond.of(-30));
                break;
        }

        if (shooterMotorL != null) {
            try {
                shooterMotorL.update();
            } catch (Throwable ignored) {}
        }
    }
}
