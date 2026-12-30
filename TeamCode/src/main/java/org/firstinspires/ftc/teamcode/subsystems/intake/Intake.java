package org.firstinspires.ftc.teamcode.subsystems.intake;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;

import dev.nextftc.robot.Mechanism;

/**
 * Intake Subsystem supporting Closed-Loop Velocity Control, Open-Loop Power Mode,
 * and Automatic Current-Based Anti-Jam Unjamming.
 *
 * Motor Specs:
 * - Upper Motor: 6000 RPM (28 Ticks/Rev) -> Max Velocity = 2800 ticks/s
 * - Lower Motor: 1620 RPM (103.8 Ticks/Rev) -> Max Velocity = 2802 ticks/s
 */
public class Intake implements Mechanism {
    public static boolean logCurrent = false;
    public static boolean useVelocityControl = true; // Set false if encoder cables are unplugged!

    public static double DEFAULT_POWER = 1.0;

    // Velocity Setpoints in Ticks/Sec
    public static double LOWER_TARGET_VELOCITY = 2200.0;
    public static double UPPER_TARGET_VELOCITY = 2200.0;

    // Anti-Jam Current Sensing Parameters
    public static boolean enableAutoUnjam = true;
    public static double JAM_CURRENT_THRESHOLD_AMPS = 7.0; // Current spike threshold to trigger unjam
    public static double AUTO_UNJAM_DURATION_MS = 350.0;  // Duration to reverse motors on jam (ms)

    private final ElapsedTime unjamTimer = new ElapsedTime();
    private boolean isAutoUnjamming = false;
    private boolean wasOnBeforeUnjam = false;

    public enum Mode {
        POWER,
        VELOCITY
    }

    public static class IntakeShaft {
        public final DcMotorEx motor;
        private Mode mode = Mode.POWER;

        public IntakeShaft(DcMotorEx motor) {
            this.motor = motor;
            if (motor != null) {
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
        }

        public Command setPower(double power) {
            return com.pedropathing.ivy.commands.Commands.instant(() -> {
                this.mode = Mode.POWER;
                if (motor != null) {
                    motor.setPower(power);
                }
            });
        }

        public Command setVelocity(double ticksPerSec) {
            return com.pedropathing.ivy.commands.Commands.instant(() -> {
                this.mode = Mode.VELOCITY;
                if (motor != null) {
                    motor.setVelocity(ticksPerSec);
                }
            });
        }

        public Command on(double targetVel, double power) {
            if (useVelocityControl) {
                return setVelocity(targetVel);
            } else {
                return setPower(power);
            }
        }

        public Command off() {
            return setPower(0);
        }

        public Command reverse(double targetVel, double power) {
            if (useVelocityControl) {
                return setVelocity(-targetVel);
            } else {
                return setPower(-power);
            }
        }

        public boolean isOn() {
            if (motor == null) return false;
            return mode == Mode.VELOCITY ? Math.abs(motor.getVelocity()) > 50 : Math.abs(motor.getPower()) > 0;
        }

        public boolean isOff() {
            return !isOn();
        }

        public double getVelocity() {
            return motor != null ? motor.getVelocity() : 0;
        }

        public double getCurrent() {
            return motor != null ? motor.getCurrent(CurrentUnit.AMPS) : 0;
        }

        public Mode getMode() {
            return mode;
        }
    }

    public final IntakeShaft lower;
    public final IntakeShaft upper;

    public Intake() {
        this((HardwareMap) null);
    }

    public Intake(Robot robot) {
        this(robot != null ? robot.hardwareMap : null);
    }

    public Intake(HardwareMap hardwareMap) {
        if (hardwareMap != null) {
            lower = new IntakeShaft(hardwareMap.get(DcMotorEx.class, "lowerIntake"));
            upper = new IntakeShaft(hardwareMap.get(DcMotorEx.class, "upperIntake"));
        } else {
            lower = new IntakeShaft(null);
            upper = new IntakeShaft(null);
        }
    }

    public Command on() {
        return sequential(
                upper.on(UPPER_TARGET_VELOCITY, DEFAULT_POWER),
                lower.on(LOWER_TARGET_VELOCITY, DEFAULT_POWER)
        );
    }

    public Command off() {
        return sequential(upper.off(), lower.off());
    }

    public Command reverse() {
        return sequential(
                upper.reverse(UPPER_TARGET_VELOCITY, DEFAULT_POWER),
                lower.reverse(LOWER_TARGET_VELOCITY, DEFAULT_POWER)
        );
    }

    public Command toggle() {
        return conditional(() -> upper.isOff() && lower.isOff(), on(), off());
    }

    public boolean isAutoUnjamming() {
        return isAutoUnjamming;
    }

    public Command command() {
        return com.pedropathing.ivy.commands.Commands.infinite(this::periodic);
    }

    @Override
    public void periodic() {
        if (!enableAutoUnjam) return;

        // Anti-Jam state machine
        if (isAutoUnjamming) {
            if (unjamTimer.milliseconds() >= AUTO_UNJAM_DURATION_MS) {
                isAutoUnjamming = false;
                if (wasOnBeforeUnjam) {
                    on().execute(); // Resume forward intaking after unjam completes
                } else {
                    off().execute();
                }
            }
        } else {
            // Monitor current spikes on upper and lower shafts while intaking
            if (lower.isOn() || upper.isOn()) {
                double upperCurrent = upper.getCurrent();
                double lowerCurrent = lower.getCurrent();

                if (upperCurrent >= JAM_CURRENT_THRESHOLD_AMPS || lowerCurrent >= JAM_CURRENT_THRESHOLD_AMPS) {
                    isAutoUnjamming = true;
                    wasOnBeforeUnjam = true;
                    unjamTimer.reset();
                    reverse().execute(); // Reverse motors for AUTO_UNJAM_DURATION_MS to clear jam
                }
            }
        }
    }
}
