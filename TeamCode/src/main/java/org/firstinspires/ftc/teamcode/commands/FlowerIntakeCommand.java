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
 * Flower Intake Command.
 * Lowers Corbicula before arriving at the flower, runs intake, and raises Corbicula when complete.
 */
public class FlowerIntakeCommand implements Command {
    private final Robot robot;
    private final double durationMs;
    private final ElapsedTime timer = new ElapsedTime();

    public FlowerIntakeCommand(Robot robot, double durationMs) {
        this.robot = robot;
        this.durationMs = durationMs;
    }

    public FlowerIntakeCommand(Robot robot) {
        this(robot, 1500);
    }

    @Override
    public void start() {
        timer.reset();

        // 1. Lower Corbicula down before intaking
        if (robot.corbicula != null) {
            robot.corbicula.down();
        }

        // 2. Turn on intake
        if (robot.intake != null) {
            robot.intake.on();
        }
    }

    @Override
    public void execute() {
        // Runs intake continuously during duration
    }

    @Override
    public boolean done() {
        return timer.milliseconds() >= durationMs;
    }

    @Override
    public void end(EndCondition endCondition) {
        // 3. Raise Corbicula up and stop intake
        if (robot.corbicula != null) {
            robot.corbicula.up();
        }
        if (robot.intake != null) {
            robot.intake.off();
        }
    }

    @Override
    public Set<Object> requirements() {
        return Collections.singleton(robot.intake);
    }

    @Override
    public int priority() { return 0; }

    @Override
    public InterruptedBehavior interruptedBehavior() { return InterruptedBehavior.END; }

    @Override
    public ConflictBehavior conflictBehavior() { return ConflictBehavior.OVERRIDE; }

    @Override
    public BlockedBehavior blockedBehavior() { return BlockedBehavior.CANCEL; }
}
