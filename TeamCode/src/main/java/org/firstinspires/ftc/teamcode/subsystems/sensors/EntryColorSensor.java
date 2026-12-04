package org.firstinspires.ftc.teamcode.subsystems.sensors;

import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystems.sensors.DualSensorIntakeSubsystem.BallType;

import java.util.Locale;

/**
 * Handles hardware mapping, I2C polling, color accumulation, and ball classification
 * for the REV Color Sensor V3 mounted at the intake ramp base.
 */
public class EntryColorSensor {
    public static double DETECTION_THRESHOLD_INCHES = 3.5;
    private static final int POLL_INTERVAL_CYCLES = 3;

    private final ColorRangeSensor sensor;
    private double lastDistance = 999.0;
    private int pollCounter = 0;

    private float sumR = 0f, sumG = 0f, sumB = 0f;
    private int sampleCount = 0;
    private BallType identifiedBall = BallType.UNKNOWN;
    private float lastGRRatio = 0f;
    private String rawColorString = "R:0.00 G:0.00 B:0.00 | Hue:0° Sat:0.00 G/R:0.00";

    public EntryColorSensor(HardwareMap hwMap, String... names) {
        this.sensor = findSensor(hwMap, names);
        if (sensor instanceof SwitchableLight) {
            ((SwitchableLight) sensor).enableLight(true);
        }
        if (sensor != null) {
            sensor.setGain(4.0f);
        }
    }

    public void update() {
        update(true);
    }

    /**
     * Smart state-aware update: Only performs I2C reads if intake is active or if
     * an element is currently mid-ramp (waiting to pass through on falling edge).
     */
    public void update(boolean active) {
        if (!active && !isTriggered()) {
            return; // Skip expensive I2C bus reads when intake is idle & clear!
        }

        pollCounter++;
        if (pollCounter >= POLL_INTERVAL_CYCLES) {
            pollCounter = 0;

            double dist = lastDistance;
            if (sensor != null) {
                try {
                    dist = sensor.getDistance(DistanceUnit.INCH);
                } catch (Exception ignored) {}
            }
            if (Double.isNaN(dist) || Double.isInfinite(dist)) {
                dist = 999.0;
            }
            lastDistance = dist;

            if (dist < DETECTION_THRESHOLD_INCHES && sensor != null) {
                NormalizedRGBA c = sensor.getNormalizedColors();
                if (c.alpha > 0.005f) {
                    float normR = c.red / c.alpha;
                    float normG = c.green / c.alpha;
                    float normB = c.blue / c.alpha;

                    sumR += normR;
                    sumG += normG;
                    sumB += normB;
                    sampleCount++;

                    float avgR = sumR / sampleCount;
                    float avgG = sumG / sampleCount;
                    float avgB = sumB / sampleCount;

                    lastGRRatio = avgG / Math.max(avgR, 0.001f);

                    float[] hsv = new float[3];
                    android.graphics.Color.colorToHSV(c.toColor(), hsv);

                    rawColorString = String.format(Locale.US,
                            "R:%.2f G:%.2f B:%.2f | Hue:%.0f° Sat:%.2f G/R:%.2f",
                            normR, normG, normB, hsv[0], hsv[1], lastGRRatio);

                    identifiedBall = classify(avgR, avgG, avgB);
                }
            }
        }
    }

    public BallType classify(float r, float g, float b) {
        if (b > r * 1.15f && b > g) {
            return BallType.BLUE_BALL;
        }
        float gr = g / Math.max(r, 0.001f);
        if (gr >= 0.90f) {
            return BallType.YELLOW_BALL;
        }
        return BallType.RED_BALL;
    }

    public boolean isTriggered() {
        return lastDistance < DETECTION_THRESHOLD_INCHES;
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
