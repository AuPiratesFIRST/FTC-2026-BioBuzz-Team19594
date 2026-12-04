package org.firstinspires.ftc.teamcode.opmodes.Auto.Blue;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.paths.interpolator.Interpolator.constant;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.math.PoseMirror;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

/**
 * Blue Alliance Autonomous: Mirrored "Wrench Dressing Auto".
 */
@Autonomous(name = "BioBuzz: Blue Wrench Dressing Auto", group = "Blue Auto")
public class BlueWrenchDressingAuto extends RobotOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose redShootingPose = poseFactory.of(54.3, 6.15, 180);
    private final Pose redOffWallShoot = poseFactory.of(54.3, 6.15 + 3, 180);
    private final Pose redCornerPose = poseFactory.of(10.5, 6.15, 180);
    private final Pose redFlowerBackup = poseFactory.of(23.5, 46.5, 180);
    private final Pose redFlowerIntake = poseFactory.of(15, 46.5, 180);
    private final Pose redParkPose = poseFactory.of(14, 94, 0);
    private final Pose redParkPoseControl = poseFactory.of(18, 32, 0);

    // Mirrored Poses for Blue Alliance
    private final Pose shootingPose = PoseMirror.mirror(redShootingPose);
    private final Pose offWallShoot = PoseMirror.mirror(redOffWallShoot);
    private final Pose cornerPose = PoseMirror.mirror(redCornerPose);
    private final Pose flowerBackup = PoseMirror.mirror(redFlowerBackup);
    private final Pose flowerIntake = PoseMirror.mirror(redFlowerIntake);
    private final Pose parkPose = PoseMirror.mirror(redParkPose);
    private final Pose parkPoseControl = PoseMirror.mirror(redParkPoseControl);

    private final Path intakeCorner = line(shootingPose, cornerPose).constant(cornerPose);
    private final Path toThirdShoot = line(cornerPose, offWallShoot).constant(shootingPose);
    private final Path prepareForFlower = line(shootingPose, flowerBackup).constant(flowerBackup);
    private final Path slamIntoFlower = line(flowerBackup, flowerIntake).constant(flowerIntake);
    private final Path backUp = line(flowerIntake, flowerBackup).constant(flowerBackup);
    private final Path toSecondShoot = line(flowerBackup, offWallShoot).constant(shootingPose);

    private final Path parkPath = curve(shootingPose, parkPoseControl, parkPose).heading(
            Interpolator.piecewise()
                    .until(0.5, constant(shootingPose))
                    .until(1.0, constant(parkPose))
    );

    @Override
    public void init() {
        super.init();
        Alliance.color = Alliance.BLUE;

        if (robot.turret != null) robot.turret.setMode(Turret.Mode.AUTO_AIM);
        if (robot.flywheel != null) robot.flywheel.setMode(Flywheel.Mode.VELOCITY);
    }

    @Override
    public void start() {
        if (robot.drivetrain != null) {
            robot.drivetrain.follower.setPose(shootingPose);
            robot.drivetrain.follower.update();
        }

        schedule(
                sequential(
                        say("Start Blue Wrench Dressing Auto"),
                        instant(() -> {
                            if (robot.flywheel != null) robot.flywheel.activate();
                            if (robot.turret != null) robot.turret.setMode(Turret.Mode.AUTO_AIM);
                        }),
                        waitUntil(() -> robot.flywheel != null && robot.flywheel.isReady()),
                        say("Firing Initial Shot"),
                        robot.scoring.fireBurstCommand(),

                        robot.corbicula.downCommand(),
                        robot.drivetrain.followPath(prepareForFlower),
                        robot.intake.on(),
                        robot.drivetrain.followPath(slamIntoFlower).raceWith(waitMs(2000)),
                        waitMs(1000),
                        robot.drivetrain.followPath(backUp),
                        robot.drivetrain.followPath(slamIntoFlower).raceWith(waitMs(2000)),
                        waitMs(1000),
                        robot.drivetrain.followPath(backUp),
                        robot.intake.off(),
                        robot.drivetrain.followPath(toSecondShoot).raceWith(waitMs(4500)),
                        robot.corbicula.upCommand(),

                        say("Firing Second Shot"),
                        robot.scoring.fireBurstCommand(),

                        parallel(
                                robot.drivetrain.followPath(intakeCorner),
                                sequential(
                                        waitUntil(() -> robot.drivetrain.follower.completion() >= 0.1),
                                        robot.intake.on()
                                )
                        ),
                        waitMs(500),
                        robot.intake.off(),
                        robot.drivetrain.followPath(toThirdShoot).raceWith(waitMs(4500)),
                        say("Firing Third Shot"),
                        robot.scoring.fireBurstCommand(),

                        robot.drivetrain.followPath(parkPath),
                        say("Parked and Finished")
                )
        );
    }

    private Command say(String something) {
        return instant(() -> telemetry.speak(something));
    }
}
