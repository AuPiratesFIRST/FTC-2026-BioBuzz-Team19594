package org.firstinspires.ftc.teamcode.subsystems.scoring;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.commands.FireBurstCommand;
import org.firstinspires.ftc.teamcode.commands.FlowerIntakeCommand;
import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * Manages scoring operations and state coordination.
 * Coordinates Flywheel, Turret, Blocker (firing window), and Corbicula (flower intake).
 */
public class ScoringSubsystem {
    private final Robot robot;

    public ScoringSubsystem(Robot robot) {
        this.robot = robot;
    }

    /**
     * Checks if flywheel is at target speed, turret is aimed, and over-center hood linkage is set for staged element.
     */
    public boolean readyToFire() {
        boolean flywheelReady = (robot.flywheel != null && robot.flywheel.isReady());
        boolean turretReady = (robot.turret != null && robot.turret.getMode() != null);
        boolean intakeReady = (robot.dualSensorIntake == null 
                || robot.dualSensorIntake.getQueuedBallCount() == 0 
                || robot.dualSensorIntake.isReadyToLaunch());
        return flywheelReady && turretReady && intakeReady;
    }

    /**
     * Synchronized burst firing command via FireBurstCommand.
     */
    public Command fireBurstCommand() {
        return new FireBurstCommand(robot);
    }

    /**
     * Deploys Corbicula down before arriving at the flower to prepare for intaking.
     */
    public Command lowerCorbiculaCommand() {
        return instant(() -> {
            if (robot.corbicula != null) robot.corbicula.down();
        });
    }

    /**
     * Retracts Corbicula up after flower intaking is complete.
     */
    public Command raiseCorbiculaCommand() {
        return instant(() -> {
            if (robot.corbicula != null) robot.corbicula.up();
        });
    }

    /**
     * Full Flower Intake sequence via FlowerIntakeCommand.
     */
    public Command flowerIntakeCommand(double durationMs) {
        return new FlowerIntakeCommand(robot, durationMs);
    }
}
