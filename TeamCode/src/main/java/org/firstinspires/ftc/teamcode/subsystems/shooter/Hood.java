package org.firstinspires.ftc.teamcode.subsystems.shooter;

import smile.interpolation.LinearInterpolation;

/**
 * Constant hood angle representation (-15 degrees from horizontal).
 * Replaces dynamic servo control with a fixed angle configuration.
 */
public class Hood {
    public static final double CONSTANT_HOOD_DEGREES = -15.0; // -15 degrees from horizontal
    public static final double CONSTANT_HOOD_ANGLE = Math.toRadians(CONSTANT_HOOD_DEGREES);
    public static final double COS_LAUNCH_ANGLE = Math.cos(CONSTANT_HOOD_ANGLE);

    /**
     * Interpolator returning the constant hood angle across any servo or distance input.
     * Maintained for backward compatibility.
     */
    public static final LinearInterpolation servoToHoodAngle = new LinearInterpolation(
            new double[]{0.0, 1.0},
            new double[]{CONSTANT_HOOD_ANGLE, CONSTANT_HOOD_ANGLE}
    );
}
