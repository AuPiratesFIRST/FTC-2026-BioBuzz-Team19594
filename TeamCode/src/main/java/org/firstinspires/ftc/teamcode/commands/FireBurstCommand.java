package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.BlockedBehavior;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.Collections;
import java.util.Set;

/**
 * Synchronized Burst Fire Command.
 * Holds Blocker while Flywheel spins up and Turret aims, then unblocks and feeds pollen to fire a burst.
 */
public class FireBurstCommand implements Command {
    private final Robot robot;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean burstStarted = false;

    public FireBurstCommand(Robot robot) {
        this.robot = robot;
    }

    @Override
    public void start() {
        burstStarted = false;
        timer.reset();

        // 1. Hold Blocker so no pollen leaks while aiming
        if (robot.blocker != null) {
            robot.blocker.block();
        }
    }

    @Override
    public void execute() {
        if (!burstStarted) {
            // Check if Flywheel is at speed and Turret is aligned
            boolean flywheelReady = (robot.flywheel != null && robot.flywheel.isReady());
            boolean scoringReady = (robot.scoring != null && robot.scoring.readyToFire());

            if (flywheelReady || scoringReady || timer.seconds() > 1.0) {
                // 2. Unblock and start intake transfer to release pollen burst
                if (robot.blocker != null) robot.blocker.unblock();
                if (robot.intake != null) robot.intake.on();
                burstStarted = true;
                timer.reset();
            }
        }
    }

    @Override
    public boolean done() {
        // Burst finishes 500ms after releasing Blocker
        return burstStarted && timer.milliseconds() >= 500;
    }

    @Override
    public void end(EndCondition endCondition) {
        // 3. Re-block and turn off intake
        if (robot.blocker != null) robot.blocker.block();
        if (robot.intake != null) robot.intake.off();
    }

    @Override
    public Set<Object> requirements() {
        return Collections.singleton(robot.flywheel);
    }

    @Override
    public int priority() { return 1; }

    @Override
    public InterruptedBehavior interruptedBehavior() { return InterruptedBehavior.END; }

    @Override
    public ConflictBehavior conflictBehavior() { return ConflictBehavior.OVERRIDE; }

    @Override
    public BlockedBehavior blockedBehavior() { return BlockedBehavior.CANCEL; }
}
