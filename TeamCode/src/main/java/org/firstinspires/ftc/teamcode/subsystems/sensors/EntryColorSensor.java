package org.firstinspires.ftc.teamcode.subsystems.sensors;

import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystems.sensors.DualSensorIntakeSubsystem.BallType;

import java.util.Locale;

/**
 * Handles hardware mapping, I2C polling, optical color accumulation, and ball classification
 * for the REV Color Sensor V3 mounted at the intake ramp base.
 */
public class EntryColorSensor {
    public static double DETECTION_THRESHOLD_INCHES = 4.5;
    public static float MIN_LIGHT_INTENSITY = 0.02f; // Minimum optical light threshold
    private static final int POLL_INTERVAL_CYCLES = 2; // Poll every 2 cycles for responsive detection

    private final ColorRangeSensor sensor;
    private double lastDistance = 999.0;
    private int pollCounter = 0;

    private float sumR = 0f, sumG = 0f, sumB = 0f;
    private int sampleCount = 0;
    private BallType identifiedBall = BallType.UNKNOWN;
    private float lastGRRatio = 0f;
    private boolean lastTriggeredState = false;
    private String rawColorString = "R:0.00 G:0.00 B:0.00 | Hue:0° G/R:0.00";

    public EntryColorSensor(HardwareMap hwMap, String... names) {
        this.sensor = findSensor(hwMap, names);
        if (sensor instanceof SwitchableLight) {
            try {
                ((SwitchableLight) sensor).enableLight(true);
            } catch (Exception ignored) {}
        }
        if (sensor != null) {
            try {
                sensor.setGain(10.0f); // Higher gain for strong optical signal
            } catch (Exception ignored) {}
        }
    }

    public void update() {
        update(true);
    }

    /**
     * Dual optical + proximity detection loop:
     * Reads distance and normalized colors to detect and classify elements reliably.
     */
    public void update(boolean active) {
        pollCounter++;
        if (pollCounter >= POLL_INTERVAL_CYCLES) {
            pollCounter = 0;

            if (sensor != null) {
                // 1. Distance Proximity Check
                try {
                    double dist = sensor.getDistance(DistanceUnit.INCH);
                    if (!Double.isNaN(dist) && !Double.isInfinite(dist)) {
                        lastDistance = dist;
                    }
                } catch (Exception ignored) {}

                // 2. Optical Normalized Colors Check
                try {
                    NormalizedRGBA c = sensor.getNormalizedColors();
                    if (c != null) {
                        float normR = c.red;
                        float normG = c.green;
                        float normB = c.blue;
                        float totalIntensity = normR + normG + normB;

                        // Trigger presence if distance < 4.5" OR optical light intensity > 0.02
                        boolean elementPresent = (lastDistance < DETECTION_THRESHOLD_INCHES) || (totalIntensity > MIN_LIGHT_INTENSITY);

                        if (elementPresent) {
                            sumR += normR;
                            sumG += normG;
                            sumB += normB;
                            sampleCount++;

                            float avgR = sumR / sampleCount;
                            float avgG = sumG / sampleCount;
                            float avgB = sumB / sampleCount;

                            lastGRRatio = avgG / Math.max(avgR, 0.001f);

                            float[] hsv = new float[3];
                            int colorInt = android.graphics.Color.rgb(
                                    (int) Math.min(255, avgR * 255),
                                    (int) Math.min(255, avgG * 255),
                                    (int) Math.min(255, avgB * 255)
                            );
                            android.graphics.Color.colorToHSV(colorInt, hsv);

                            rawColorString = String.format(Locale.US,
                                    "R:%.2f G:%.2f B:%.2f | Hue:%.0f° G/R:%.2f",
                                    avgR, avgG, avgB, hsv[0], lastGRRatio);

                            identifiedBall = classify(avgR, avgG, avgB);
                            lastTriggeredState = true;
                        } else {
                            if (lastTriggeredState) {
                                resetAccumulators();
                                lastTriggeredState = false;
                            }
                        }
                    }
                } catch (Exception ignored) {}
            }
        }
    }

    /**
     * Multi-criteria HSV Hue + RGB ratio classification:
     * - Blue Element: Hue in 180°–260° or Blue > 1.15 * Red
     * - Yellow Pollen: Hue in 35°–85° or Green/Red ratio >= 0.85
     * - Red Element: Red dominates with low hue
     */
    public BallType classify(float r, float g, float b) {
        int colorInt = android.graphics.Color.rgb(
                (int) Math.min(255, r * 255),
                (int) Math.min(255, g * 255),
                (int) Math.min(255, b * 255)
        );
        float[] hsv = new float[3];
        android.graphics.Color.colorToHSV(colorInt, hsv);
        float hue = hsv[0];

        // 1. Blue Element: Hue in 180°–260° or Blue dominates
        if ((hue >= 180f && hue <= 260f) || (b > r * 1.15f && b > g)) {
            return BallType.BLUE_BALL;
        }

        // 2. Yellow Pollen: Hue in 35°–85° or Green/Red ratio >= 0.85
        float gr = g / Math.max(r, 0.001f);
        if ((hue >= 35f && hue <= 85f) || (gr >= 0.85f && r > 0.02f)) {
            return BallType.YELLOW_BALL;
        }

        // 3. Red Element: Red dominates
        return BallType.RED_BALL;
    }

    public boolean isTriggered() {
        return lastTriggeredState || (lastDistance < DETECTION_THRESHOLD_INCHES);
    }

    public void resetAccumulators() {
        sumR = 0f;
        sumG = 0f;
        sumB = 0f;
        sampleCount = 0;
    }

    public double getDistance() { return lastDistance; }
    public BallType getIdentifiedBall() { return identifiedBall; }
    public float getLastGRRatio() { return lastGRRatio; }
    public String getRawColorString() { return rawColorString; }

    private static ColorRangeSensor findSensor(HardwareMap hwMap, String... names) {
        if (hwMap == null) return null;
        for (String name : names) {
            try {
                ColorRangeSensor s = hwMap.get(ColorRangeSensor.class, name);
                if (s != null) return s;
            } catch (Exception ignored) {}
        }
        return null;
    }
}
