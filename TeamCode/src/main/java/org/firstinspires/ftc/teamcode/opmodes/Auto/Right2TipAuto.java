package org.firstinspires.ftc.teamcode.opmodes.Auto;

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

import org.firstinspires.ftc.teamcode.math.PoseMirror;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.vision.AprilTagNavigator;

public abstract class Right2TipAuto extends RobotOpMode {

    protected final Alliance alliance;
    protected final PoseFactory poseFactory = PoseFactory.degrees();

    protected final Pose redStart = poseFactory.of(54.3, 6.15, 180);
    protected final Pose redCornerPose = poseFactory.of(10.5, 6.15, 180);
    protected final Pose redShootByFlower = poseFactory.of(62.5, 132.5, 270);
    protected final Pose redFlowerBackup = poseFactory.of(46.5, 118, 90);
    protected final Pose redFlowerIntake = poseFactory.of(46.5, 125.5, 90);
    protected final Pose redParkPose = poseFactory.of(14, 94, 0);

    protected final Pose start;
    protected final Pose cornerPose;
    protected final Pose shootByFlower;
    protected final Pose flowerBackup;
    protected final Pose flowerIntake;
    protected final Pose parkPose;

    protected final Path intakeCorner;
    protected final Path toSecondShoot;
    protected final Path intakeFlowerLittleBackup;
    protected final Path intakeFlowerForward;
    protected final Path intakeFlowerBigBackup;
    protected final Path toThirdShoot;
    protected final Path park;

    public Right2TipAuto(Alliance alliance) {
        this.alliance = alliance;

        if (alliance == Alliance.RED) {
            start = redStart;
            cornerPose = redCornerPose;
            shootByFlower = redShootByFlower;
            flowerBackup = redFlowerBackup;
            flowerIntake = redFlowerIntake;
            parkPose = redParkPose;

            intakeCorner = line(start, cornerPose).constant(cornerPose);
            toSecondShoot = curve(
                    cornerPose,
                    poseFactory.of(35, 24, 0),
                    poseFactory.of(6, 112, 0),
                    shootByFlower
            ).heading(
                    Interpolator.piecewise()
                            .until(0.2, Interpolator.constant(cornerPose))
                            .until(1.0, Interpolator.constant(shootByFlower))
            );
            intakeFlowerLittleBackup = line(shootByFlower, flowerBackup).heading(
                    Interpolator.piecewise()
                            .until(0.5, Interpolator.constant(shootByFlower))
                            .until(1.0, Interpolator.linear(shootByFlower, flowerBackup))
            );
            intakeFlowerForward = line(flowerBackup, flowerIntake).constant(flowerIntake);
            intakeFlowerBigBackup = line(flowerIntake, flowerBackup).constant(flowerBackup);
            toThirdShoot = curve(
                    flowerIntake,
                    poseFactory.of(50, 100, 0),
                    shootByFlower).heading(
                    Interpolator.piecewise()
                            .until(0.5, Interpolator.constant(flowerIntake))
                            .until(1.0, Interpolator.constant(shootByFlower))
            );
            park = curve(
                    shootByFlower,
                    poseFactory.of(50, 97, 0),
                    parkPose
            ).tangent();
        } else {
            start = PoseMirror.mirror(redStart);
            cornerPose = PoseMirror.mirror(redCornerPose);
            shootByFlower = PoseMirror.mirror(redShootByFlower);
            flowerBackup = PoseMirror.mirror(redFlowerBackup);
            flowerIntake = PoseMirror.mirror(redFlowerIntake);
            parkPose = PoseMirror.mirror(redParkPose);

            intakeCorner = line(start, cornerPose).constant(cornerPose);
            toSecondShoot = curve(
                    cornerPose,
                    PoseMirror.mirror(poseFactory.of(35, 24, 0)),
                    PoseMirror.mirror(poseFactory.of(6, 112, 0)),
                    shootByFlower
            ).heading(
                    Interpolator.piecewise()
                            .until(0.2, Interpolator.constant(cornerPose))
                            .until(1.0, Interpolator.constant(shootByFlower))
            );
            intakeFlowerLittleBackup = line(shootByFlower, flowerBackup).heading(
                    Interpolator.piecewise()
                            .until(0.5, Interpolator.constant(shootByFlower))
                            .until(1.0, Interpolator.linear(shootByFlower, flowerBackup))
            );
            intakeFlowerForward = line(flowerBackup, flowerIntake).constant(flowerIntake);
            intakeFlowerBigBackup = line(flowerIntake, flowerBackup).constant(flowerBackup);
            toThirdShoot = curve(
                    flowerIntake,
                    PoseMirror.mirror(poseFactory.of(50, 100, 0)),
                    shootByFlower).heading(
                    Interpolator.piecewise()
                            .until(0.5, Interpolator.constant(flowerIntake))
                            .until(1.0, Interpolator.constant(shootByFlower))
            );
            park = curve(
                    shootByFlower,
                    PoseMirror.mirror(poseFactory.of(50, 97, 0)),
                    parkPose
            ).tangent();
        }
    }

    @Override
    public void init() {
        super.init();
        Alliance.color = alliance;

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
                        say("Start " + alliance + " Right 2 Tip Auto"),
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
