package org.firstinspires.ftc.teamcode.subsystems.sensors;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedList;
import java.util.List;

/**
 * High-Speed Modular Dual-Sensor Intake Subsystem.
 *
 * Orchestrates:
 * - {@link EntryColorSensor}: REV Color Sensor V3 at ramp base for color/element classification.
 * - {@link TopLaserSensor}: goBILDA Digital Laser Distance Sensor at pre-shooter for instant staging.
 * - {@link OverCenterHood}: Dynamic linkage servo for small vs. large element hard stops.
 * - FIFO Queue: LinkedList pattern tracking up to 4 elements.
 */
public class DualSensorIntakeSubsystem {

    public static final int MAX_QUEUE_CAPACITY = 4;

    public enum BallType {
        YELLOW_BALL,   // Small Pollen element (Yellow)
        RED_BALL,      // Red Alliance element
        BLUE_BALL,     // Blue Alliance element
        ALLIANCE_BALL, // Generic Alliance element fallback
        UNKNOWN        // Unclassified / Noise
    }

    private final EntryColorSensor entrySensor;
    private final TopLaserSensor topLaserSensor;
    private final OverCenterHood hood;

    private final LinkedList<BallType> ballQueue = new LinkedList<>();
    private final boolean isRedAlliance;

    private boolean entryWasTriggered = false;
    private boolean topWasTriggered = false;

    public DualSensorIntakeSubsystem(HardwareMap hardwareMap, boolean isRedAlliance) {
        this.isRedAlliance = isRedAlliance;

        this.entrySensor = new EntryColorSensor(hardwareMap, "entrySensor", "entry_sensor");
        this.topLaserSensor = new TopLaserSensor(hardwareMap, "topLaserSensor", "top_sensor_digital", "topSensor", "top_sensor", "laserDigitalInput");
        this.hood = new OverCenterHood(hardwareMap, "hoodServo", "hood_servo");
    }

    public Command command() {
        return infinite(this::update);
    }

    public void update() {
        update(true);
    }

    /**
     * Smart state-aware update logic:
     * - Entry Sensor (REV Color V3 over I2C): Only polled when intake is running or element is mid-ramp.
     * - Top Sensor (goBILDA Digital Laser): Instant 0.001ms GPIO read on every loop.
     */
    public void update(boolean intakeActive) {
        // 1. Update Entry Sensor (Ramp Base)
        entrySensor.update(intakeActive);
        boolean entryTriggered = entrySensor.isTriggered();

        if (entryTriggered) {
            if (!entryWasTriggered) {
                // Rising edge: A new ball entered the ramp!
                BallType detected = entrySensor.getIdentifiedBall();
                BallType toAdd = (detected != BallType.UNKNOWN) ? detected : BallType.YELLOW_BALL;

                if (ballQueue.size() < MAX_QUEUE_CAPACITY) {
                    ballQueue.addLast(toAdd);
                    if (ballQueue.size() == 1) {
                        hood.applyForBallType(toAdd);
                    }
                }
                entryWasTriggered = true;
            } else {
                // Continuously refine classification while ball sits in entry zone
                BallType detected = entrySensor.getIdentifiedBall();
                if (!ballQueue.isEmpty() && detected != BallType.UNKNOWN) {
                    ballQueue.set(ballQueue.size() - 1, detected);
                    if (ballQueue.size() == 1) {
                        hood.applyForBallType(detected);
                    }
                }
            }
        } else {
            if (entryWasTriggered) {
                // Falling edge: Ball passed entry sensor; reset state for next ball!
                entrySensor.resetAccumulators();
                entryWasTriggered = false;
            }
        }

        // 2. Update Top Sensor (Digital Laser at Pre-Shooter)
        topLaserSensor.update();
        boolean topTriggered = topLaserSensor.isTriggered();

        if (topTriggered && !topWasTriggered) {
            // Rising edge: Ball reached staging chamber
            if (!ballQueue.isEmpty()) {
                hood.applyForBallType(ballQueue.peekFirst());
            }
            topWasTriggered = true;
        } else if (!topTriggered && topWasTriggered) {
            // Falling edge: Ball fed into flywheel chamber & launched!
            onBallLaunched();
            topWasTriggered = false;
        }
    }

    public BallType classify(float r, float g, float b) {
        return entrySensor.classify(r, g, b);
    }

    public BallType identifyBall(ColorRangeSensor sensor) {
        return entrySensor.getIdentifiedBall();
    }

    public void onBallLaunched() {
        if (!ballQueue.isEmpty()) {
            BallType launched = ballQueue.pollFirst();

            if (!ballQueue.isEmpty()) {
                BallType nextBall = ballQueue.peekFirst();
                if (nextBall != launched) {
                    hood.applyForBallType(nextBall);
                }
            }
        }
    }

    // ==================== DIAGNOSTIC & PATTERN QUERY METHODS ====================

    public double getEntryDistance() {
        return entrySensor.getDistance();
    }

    public double getTopDistance() {
        return topLaserSensor.getDistanceEquivalent();
    }

    public boolean isEntryTriggered() {
        return entryWasTriggered;
    }

    public String getEntryRawColorString() {
        return entrySensor.getRawColorString();
    }

    public BallType getDetectedEntryColor() {
        return entrySensor.getIdentifiedBall();
    }

    public float getLastGRRatio() {
        return entrySensor.getLastGRRatio();
    }

    public List<BallType> getQueuePattern() {
        return Collections.unmodifiableList(new ArrayList<>(ballQueue));
    }

    public boolean isAllPollen() {
        if (ballQueue.isEmpty()) return false;
        for (BallType type : ballQueue) {
            if (type != BallType.YELLOW_BALL) return false;
        }
        return true;
    }

    public boolean isAllianceBall(BallType type) {
        if (type == BallType.ALLIANCE_BALL) return true;
        if (isRedAlliance && type == BallType.RED_BALL) return true;
        return !isRedAlliance && type == BallType.BLUE_BALL;
    }

    public boolean isAllAlliance() {
        if (ballQueue.isEmpty()) return false;
        for (BallType type : ballQueue) {
            if (!isAllianceBall(type)) return false;
        }
        return true;
    }

    public BallType getStagedBall() {
        return ballQueue.peekFirst();
    }

    public boolean isBallStagedAtTop() {
        return topWasTriggered;
    }

    public boolean isOverCenterLocked() {
        return hood.isOverCenterLocked();
    }

    public boolean isReadyToLaunch() {
        if (!isBallStagedAtTop() || ballQueue.isEmpty()) {
            return false;
        }

        BallType staged = ballQueue.peekFirst();
        if (staged == BallType.YELLOW_BALL) {
            return isOverCenterLocked();
        } else {
            return !isOverCenterLocked();
        }
    }

    public void setOverCenterLocked(boolean locked) {
        hood.setLockedOverCenter(locked);
    }

    public int getQueuedBallCount() {
        return ballQueue.size();
    }

    public void clearQueue() {
        ballQueue.clear();
        entryWasTriggered = false;
        topWasTriggered = false;
        entrySensor.resetAccumulators();
    }

    /**
     * Preloads the FIFO queue with yellow pollen elements (e.g. 4 pollen preloads for Autonomous)
     * and sets the Over-Center Hood immediately to small ball locked position.
     */
    public void preloadPollen(int count) {
        ballQueue.clear();
        for (int i = 0; i < count; i++) {
            ballQueue.add(BallType.YELLOW_BALL);
        }
        if (!ballQueue.isEmpty()) {
            hood.applyForBallType(BallType.YELLOW_BALL);
        }
    }
}
