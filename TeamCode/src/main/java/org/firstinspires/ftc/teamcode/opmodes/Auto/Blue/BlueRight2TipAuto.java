package org.firstinspires.ftc.teamcode.opmodes.Auto.Blue;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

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
import org.firstinspires.ftc.teamcode.vision.AprilTagNavigator;

/**
 * Blue Alliance Autonomous: Mirrored "Right 2 Tip Auto" with Vision Tip Verification.
 */
@Autonomous(name = "BioBuzz: Blue Right 2 Tip Auto", group = "Blue Auto")
public class BlueRight2TipAuto extends RobotOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose redStart = poseFactory.of(54.3, 6.15, 180);
    private final Pose redCornerPose = poseFactory.of(10.5, 6.15, 180);
    private final Pose redShootByFlower = poseFactory.of(62.5, 132.5, 270);
    private final Pose redFlowerBackup = poseFactory.of(46.5, 118, 90);
    private final Pose redFlowerIntake = poseFactory.of(46.5, 125.5, 90);
    private final Pose redParkPose = poseFactory.of(14, 94, 0);

    // Mirrored Poses for Blue Alliance
    private final Pose start = PoseMirror.mirror(redStart);
    private final Pose cornerPose = PoseMirror.mirror(redCornerPose);
    private final Pose shootByFlower = PoseMirror.mirror(redShootByFlower);
    private final Pose flowerBackup = PoseMirror.mirror(redFlowerBackup);
    private final Pose flowerIntake = PoseMirror.mirror(redFlowerIntake);
    private final Pose parkPose = PoseMirror.mirror(redParkPose);

    private final Path intakeCorner = line(start, cornerPose).constant(cornerPose);

    private final Path toSecondShoot = curve(
            cornerPose,
            PoseMirror.mirror(poseFactory.of(35, 24, 0)),
            PoseMirror.mirror(poseFactory.of(6, 112, 0)),
            shootByFlower
    ).heading(
            Interpolator.piecewise()
                    .until(0.2, Interpolator.constant(cornerPose))
                    .until(1.0, Interpolator.constant(shootByFlower))
    );

    private final Path intakeFlowerLittleBackup = line(shootByFlower, flowerBackup).heading(
            Interpolator.piecewise()
                    .until(0.5, Interpolator.constant(shootByFlower))
                    .until(1.0, Interpolator.linear(shootByFlower, flowerBackup))
    );
    private final Path intakeFlowerForward = line(flowerBackup, flowerIntake).constant(flowerIntake);
    private final Path intakeFlowerBigBackup = line(flowerIntake, flowerBackup).constant(flowerBackup);

    private final Path toThirdShoot = curve(
            flowerIntake,
            PoseMirror.mirror(poseFactory.of(50, 100, 0)),
            shootByFlower).heading(
            Interpolator.piecewise()
                    .until(0.5, Interpolator.constant(flowerIntake))
                    .until(1.0, Interpolator.constant(shootByFlower))
    );

    private final Path park = curve(
            shootByFlower,
            PoseMirror.mirror(poseFactory.of(50, 97, 0)),
            parkPose
    ).tangent();

    @Override
    public void init() {
        super.init();
        Alliance.color = Alliance.BLUE;

        if (robot.turret != null) robot.turret.setMode(Turret.Mode.AUTO_AIM);
        if (robot.flywheel != null) robot.flywheel.setMode(Flywheel.Mode.VELOCITY);
    }

    private boolean isGoalDownOrTipping() {
        if (robot.vision == null) return false;
        AprilTagNavigator nav = robot.vision.getAprilTagNavigator();
        return nav.isTargetDown() || nav.getVerticalDirection() == AprilTagNavigator.VerticalDirection.MOVING_DOWN;
    }

    private Command verifyTipOrTimeout() {
        return race(
                waitUntil(this::isGoalDownOrTipping),
                waitMs(1000)
        );
    }

    private Command say(String text) {
        return instant(() -> telemetry.speak(text));
    }

    @Override
    public void start() {
        robot.drivetrain.follower.setPose(start);
        robot.drivetrain.follower.update();

        schedule(
                sequential(
                        say("Start Blue Right 2 Tip Auto"),
                        instant(() -> {
                            if (robot.flywheel != null) robot.flywheel.setMode(Flywheel.Mode.VELOCITY);
                            if (robot.turret != null) robot.turret.setMode(Turret.Mode.AUTO_AIM);
                            if (robot.blocker != null) robot.blocker.block();
                        }),

                        say("Aiming First Shot"),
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

                        parallel(
                                robot.drivetrain.followPath(toSecondShoot),
                                sequential(
                                        waitUntil(() -> robot.drivetrain.follower.completion() >= 0.1),
                                        say("Heading to second shoot")
                                )
                        ),
                        waitUntil(() -> !robot.drivetrain.follower.isBusy()),

                        say("Firing second shoot burst"),
                        robot.scoring.fireBurstCommand(),

                        say("Checking goal tip status"),
                        verifyTipOrTimeout(),

                        conditional(
                                this::isGoalDownOrTipping,
                                sequential(
                                        say("Goal tipped! Deploying corbicula for flower intake"),
                                        robot.corbicula.downCommand(),
                                        robot.intake.on(),
                                        robot.drivetrain.followPath(intakeFlowerLittleBackup),
                                        robot.drivetrain.followPath(intakeFlowerForward).raceWith(waitMs(1500)),
                                        robot.corbicula.upCommand(),
                                        robot.drivetrain.followPath(toThirdShoot),
                                        waitUntil(() -> !robot.drivetrain.follower.isBusy()),
                                        robot.scoring.fireBurstCommand()
                                ),
                                sequential(
                                        say("Goal still UP. Deploying corbicula to shoot more"),
                                        robot.corbicula.downCommand(),
                                        robot.intake.on(),
                                        robot.drivetrain.followPath(intakeFlowerLittleBackup),
                                        robot.drivetrain.followPath(intakeFlowerForward).raceWith(waitMs(1500)),
                                        robot.drivetrain.followPath(intakeFlowerBigBackup),
                                        robot.drivetrain.followPath(intakeFlowerForward).raceWith(waitMs(1500)),
                                        robot.corbicula.upCommand(),
                                        robot.drivetrain.followPath(toThirdShoot),
                                        waitUntil(() -> !robot.drivetrain.follower.isBusy()),
                                        say("Firing extra burst shot"),
                                        robot.scoring.fireBurstCommand()
                                )
                        ),

                        robot.drivetrain.followPath(park),
                        say("Parked and finished")
                )
        );
    }
}
