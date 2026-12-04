package org.firstinspires.ftc.teamcode.subsystems.sensors;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Handles hardware mapping and instant GPIO digital reading for the
 * goBILDA Laser Distance Sensor operating in active-HIGH Digital Mode.
 */
public class TopLaserSensor {
    private final DigitalChannel laserChannel;
    private boolean lastState = false;

    public TopLaserSensor(HardwareMap hwMap, String... names) {
        this.laserChannel = findDigitalChannel(hwMap, names);
    }

    public void update() {
        if (laserChannel != null) {
            try {
                lastState = laserChannel.getState();
            } catch (Exception ignored) {
                lastState = false;
            }
        }
    }

    public boolean isTriggered() {
        return lastState;
    }

    public double getDistanceEquivalent() {
        return lastState ? 0.0 : 999.0;
    }

    private static DigitalChannel findDigitalChannel(HardwareMap hwMap, String... names) {
        if (hwMap == null) return null;
        for (String name : names) {
            try {
                if (hwMap.digitalChannel.contains(name)) {
                    DigitalChannel channel = hwMap.get(DigitalChannel.class, name);
                    if (channel != null) {
                        channel.setMode(DigitalChannel.Mode.INPUT);
                        return channel;
                    }
                }
            } catch (Exception ignored) {}
        }
        return null;
    }
}
