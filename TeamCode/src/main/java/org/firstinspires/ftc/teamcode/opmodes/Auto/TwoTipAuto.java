package org.firstinspires.ftc.teamcode.opmodes.Auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

/**
 * Base Abstract Class for 2-Tip High Scoring Autonomous.
 * Encapsulates all sequence logic in one single file.
 */
public abstract class TwoTipAuto extends RobotOpMode {

    protected final Alliance alliance;
    protected TwoTipPaths paths;

    public TwoTipAuto(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        super.init();
        Alliance.color = alliance;

        if (robot.drivetrain != null) {
            paths = new TwoTipPaths(robot.drivetrain.follower, alliance);
        }

        if (robot.turret != null) robot.turret.setMode(Turret.Mode.AUTO_AIM);
        if (robot.flywheel != null) robot.flywheel.setMode(Flywheel.Mode.VELOCITY);
    }

    @Override
    public void start() {
        if (robot.drivetrain != null && paths != null) {
            robot.drivetrain.follower.setPose(paths.start());
            robot.drivetrain.follower.update();
        }

        com.pedropathing.ivy.Scheduler.schedule(
                sequential(
                        // Setup & Initial Firing Sequence
                        instant(() -> {
                            if (robot.flywheel != null) robot.flywheel.activate();
                            if (robot.turret != null) robot.turret.setMode(Turret.Mode.AUTO_AIM);
                            if (robot.blocker != null) robot.blocker.block();
                        }),
                        waitMs(500),
                        robot.scoring.fireBurstCommand(),

                        // Spike Drive & Shot
                        robot.intake.on(),
                        paths.spike().raceWith(waitMs(2000)),
                        paths.spikeShoot().raceWith(waitMs(5000)),
                        waitUntil(() -> robot.drivetrain != null && !robot.drivetrain.follower.isBusy()),
                        waitMs(250),
                        robot.scoring.fireBurstCommand(),

                        // Flower 1 Intake & Shot
                        robot.intake.on(),
                        robot.corbicula.downCommand(),
                        paths.flower1().raceWith(waitMs(3000)),
                        robot.corbicula.upCommand(),
                        waitMs(1000),
                        paths.flower1Shoot().raceWith(waitMs(2000)),
                        waitUntil(() -> robot.drivetrain != null && !robot.drivetrain.follower.isBusy()),
                        robot.scoring.fireBurstCommand(),

                        // Flower 2 Intake & Shot
                        robot.intake.on(),
                        robot.corbicula.downCommand(),
                        paths.flower2().raceWith(waitMs(5000)),
                        waitMs(1000),
                        robot.corbicula.upCommand(),
                        paths.scan().raceWith(waitMs(5000)),
                        paths.score(),
                        waitUntil(() -> robot.drivetrain != null && !robot.drivetrain.follower.isBusy()),
                        waitMs(250),
                        robot.scoring.fireBurstCommand(),

                        // Park
                        robot.intake.off(),
                        paths.park().raceWith(waitMs(2000)),
                        waitUntil(() -> robot.drivetrain != null && !robot.drivetrain.follower.isBusy())
                )
        );
    }
}
