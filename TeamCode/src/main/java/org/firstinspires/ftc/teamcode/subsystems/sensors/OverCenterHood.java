package org.firstinspires.ftc.teamcode.subsystems.sensors;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import org.firstinspires.ftc.teamcode.subsystems.sensors.DualSensorIntakeSubsystem.BallType;

/**
 * Manages the goBILDA 2000 Series 25-4 Super Speed Servo positioning for the
 * over-center dynamic hood linkage (small pollen vs large alliance element hard stops).
 */
@Config
public class OverCenterHood {
    public static double HOOD_SMALL_BALL_POS = 0.85; // Locked over-center (Small / Yellow Pollen)
    public static double HOOD_LARGE_BALL_POS = 0.15; // Retracted position (Large / Alliance ball)

    private final NextServo hoodServo;
    private double currentTarget = HOOD_LARGE_BALL_POS;

    public OverCenterHood(HardwareMap hwMap, String... names) {
        this.hoodServo = createServo(hwMap, names);
        if (hoodServo != null) {
            try { hoodServo.setPwmRange(500.0, 2500.0); } catch (Throwable ignored) {}
        }
        try {
            setPosition(HOOD_LARGE_BALL_POS);
        } catch (Throwable ignored) {}
    }

    public void applyForBallType(BallType type) {
        if (type == BallType.YELLOW_BALL) {
            setLockedOverCenter(true);
        } else {
            setLockedOverCenter(false);
        }
    }

    public void setLockedOverCenter(boolean locked) {
        setPosition(locked ? HOOD_SMALL_BALL_POS : HOOD_LARGE_BALL_POS);
    }

    public void setPosition(double pos) {
        if (hoodServo != null && Math.abs(currentTarget - pos) > 0.01) {
            currentTarget = pos;
            hoodServo.setPosition(pos);
        }
    }

    public boolean isOverCenterLocked() {
        return Math.abs(currentTarget - HOOD_SMALL_BALL_POS) < 0.05;
    }

    public double getCurrentTarget() {
        return currentTarget;
    }

    private static NextServo createServo(HardwareMap hwMap, String... names) {
        if (hwMap == null) return null;
        for (String name : names) {
            try {
                if (hwMap.servo.contains(name)) {
                    return new NextServo(name, 0.005, NextMotor.Direction.FORWARD);
                }
            } catch (Exception ignored) {}
        }
        return null;
    }
}
