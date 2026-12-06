package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.Robot;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

/**
 * Dual-Servo Corbicula Subsystem using NextServo for accurate PWM range & position caching.
 * Synchronizes corbicula1 and corbicula2 servos to rotate simultaneously.
 */
@Config
public class Corbicula implements Mechanism {

    public enum State {
        UP,
        DOWN
    }

    public static double UP_POSITION = 0.6;
    public static double DOWN_POSITION = 0;

    public static double PWM_LOWER_US = 500.0;
    public static double PWM_UPPER_US = 2500.0;

    public static boolean enableSecondServo = true; // Enables both corbicula1 and corbicula2 servos
    public static boolean reverseServo1 = false;
    public static boolean reverseServo2 = true;

    private final NextServo corbicula1;
    private final NextServo corbicula2;
    private State state = State.DOWN;

    public Corbicula() {
        this((HardwareMap) null);
    }

    public Corbicula(Robot robot) {
        this(robot != null ? robot.hardwareMap : null);
    }

    public Corbicula(HardwareMap hardwareMap) {
        NextServo s1 = null;
        NextServo s2 = null;

        if (hardwareMap != null) {
            s1 = createNextServo(hardwareMap, "corbicula1", "corbicula", "corbiculaServo", "corbicula_servo");
            s2 = createNextServo(hardwareMap, "corbicula2", "corbicula_servo2");
        }

        this.corbicula1 = s1;
        this.corbicula2 = s2;

        if (corbicula1 != null) {
            try { corbicula1.setPwmRange(PWM_LOWER_US, PWM_UPPER_US); } catch (Throwable ignored) {}
        }
        if (enableSecondServo && corbicula2 != null) {
            try { corbicula2.setPwmRange(PWM_LOWER_US, PWM_UPPER_US); } catch (Throwable ignored) {}
        }

        try {
            down();
        } catch (Throwable ignored) {}
    }

    private static NextServo createNextServo(HardwareMap hwMap, String... names) {
        for (String name : names) {
            try {
                if (hwMap.servo.contains(name)) {
                    return new NextServo(name, 0.005, NextMotor.Direction.FORWARD);
                }
            } catch (Exception ignored) {}
        }
        return null;
    }

    public State getState() {
        return state;
    }

    public boolean isUp() {
        return state == State.UP;
    }

    public boolean isDown() {
        return state == State.DOWN;
    }

    public void up() {
        state = State.UP;
        setPosition(UP_POSITION);
    }

    public void down() {
        state = State.DOWN;
        setPosition(DOWN_POSITION);
    }

    public void toggle() {
        if (state == State.UP) {
            down();
        } else {
            up();
        }
    }

    public void setPosition(double position) {
        double clipped = Range.clip(position, 0.0, 1.0);

        if (corbicula1 != null) {
            corbicula1.setPosition(reverseServo1 ? 1.0 - clipped : clipped);
        }
        if (enableSecondServo && corbicula2 != null) {
            corbicula2.setPosition(reverseServo2 ? 1.0 - clipped : clipped);
        }
    }

    public double getPosition() {
        if (corbicula1 != null) return corbicula1.getPosition();
        if (corbicula2 != null) return corbicula2.getPosition();
        return state == State.UP ? UP_POSITION : DOWN_POSITION;
    }

    public Command upCommand() {
        return instant(this::up);
    }

    public Command downCommand() {
        return instant(this::down);
    }

    public Command toggleCommand() {
        return instant(this::toggle);
    }

    @Override
    public void periodic() {
        // Subsystem periodic update
    }
}
