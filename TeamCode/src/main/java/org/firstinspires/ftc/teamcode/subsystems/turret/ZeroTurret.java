package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Absolute Position Zeroing Utility for Turret using REV Thru-Bore Encoder via OctoQuad.
 *
 * Reads the PWM pulse-width signal from a REV Thru-Bore encoder (1us to 1024us = 0 to 360 deg)
 * connected to OctoQuad Channel 6 or 7 to zero the motor's encoder position on startup.
 */
@Config
public class ZeroTurret {

    public static String OCTOQUAD_NAME = "octoquad";
    public static int OCTOQUAD_CHANNEL = 6; // Default channel 6 (or 7) for turret absolute encoder
    public static double ZERO_OFFSET_DEGREES = 0.0; // Calibrated offset in degrees when turret points forward
    public static boolean ENABLE_OCTOQUAD_ZEROING = false; // Set to true after PedroPathing tuning is complete

    public static final double REV_ENCODER_MAX_US = 1024.0;
    public static final double DEGREES_PER_US = 360.0 / REV_ENCODER_MAX_US;

    /**
     * Reads absolute angle from OctoQuad REV Thru-Bore absolute encoder pulse width.
     *
     * @param octoquad OctoQuad hardware instance
     * @param channel Channel number (e.g. 6 or 7)
     * @return Absolute angle in degrees (-180 to 180), or Double.NaN if invalid/not reading.
     */
    public static double readAbsoluteAngleDegrees(OctoQuad octoquad, int channel) {
        if (octoquad == null) return Double.NaN;

        try {
            // OctoQuad returns pulse width in microseconds when channel is in pulse-width mode
            int pulseUs = octoquad.readSinglePosition_Caching(channel);

            // REV Thru-Bore absolute output valid range is 1us to 1024us
            if (pulseUs < 1 || pulseUs > 1025) {
                return Double.NaN;
            }

            double rawDegrees = pulseUs * DEGREES_PER_US;
            double calibratedDegrees = rawDegrees - ZERO_OFFSET_DEGREES;

            // Normalize to range [-180, 180] degrees
            while (calibratedDegrees > 180.0) calibratedDegrees -= 360.0;
            while (calibratedDegrees < -180.0) calibratedDegrees += 360.0;

            return calibratedDegrees;
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    /**
     * Zeroes the motor turret position on OpMode startup using the absolute encoder.
     *
     * @param hardwareMap FTC HardwareMap
     * @param turret Motor Turret subsystem instance
     * @param telemetry Telemetry for status readout (optional, can be null)
     * @return true if successfully zeroed from absolute encoder, false if fallback was used.
     */
    public static boolean zeroOnStartup(HardwareMap hardwareMap, Turret turret, Telemetry telemetry) {
        if (!ENABLE_OCTOQUAD_ZEROING) {
            if (telemetry != null) {
                telemetry.addData("Turret Zero", "OctoQuad zeroing disabled (Fallback: assuming 0°)");
            }
            return false;
        }

        if (hardwareMap == null || turret == null) {
            return false;
        }

        try {
            OctoQuad octoquad = hardwareMap.get(OctoQuad.class, OCTOQUAD_NAME);
            if (octoquad != null) {
                double absAngleDeg = readAbsoluteAngleDegrees(octoquad, OCTOQUAD_CHANNEL);

                if (!Double.isNaN(absAngleDeg)) {
                    turret.setAngleDegrees(absAngleDeg);
                    if (telemetry != null) {
                        telemetry.addData("Turret Zero", "SUCCESS via OctoQuad Ch %d: %.2f°", OCTOQUAD_CHANNEL, absAngleDeg);
                    }
                    return true;
                }
            }
        } catch (Exception e) {
            // OctoQuad hardware not found or unplugged
        }

        // Fallback case when OctoQuad is not connected / not found
        if (telemetry != null) {
            telemetry.addData("Turret Zero", "WARNING: OctoQuad not found on Ch %d! (Fallback: 0°)", OCTOQUAD_CHANNEL);
        }
        turret.setAngleDegrees(0.0);
        return false;
    }
}
