package org.firstinspires.ftc.teamcode.opmodes.Auto;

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

import org.firstinspires.ftc.teamcode.math.PoseMirror;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

public abstract class WrenchDressingAuto extends RobotOpMode {

    protected final Alliance alliance;
    protected final PoseFactory poseFactory = PoseFactory.degrees();

    protected final Pose redShootingPose = poseFactory.of(54.3, 6.15, 180);
    protected final Pose redOffWallShoot = poseFactory.of(54.3, 6.15 + 3, 180);
    protected final Pose redCornerPose = poseFactory.of(10.5, 6.15, 180);
    protected final Pose redFlowerBackup = poseFactory.of(23.5, 46.5, 180);
    protected final Pose redFlowerIntake = poseFactory.of(15, 46.5, 180);
    protected final Pose redParkPose = poseFactory.of(14, 94, 0);
    protected final Pose redParkPoseControl = poseFactory.of(18, 32, 0);

    protected final Pose shootingPose;
    protected final Pose offWallShoot;
    protected final Pose cornerPose;
    protected final Pose flowerBackup;
    protected final Pose flowerIntake;
    protected final Pose parkPose;
    protected final Pose parkPoseControl;

    protected final Path intakeCorner;
    protected final Path toThirdShoot;
    protected final Path prepareForFlower;
    protected final Path slamIntoFlower;
    protected final Path backUp;
    protected final Path toSecondShoot;
    protected final Path parkPath;

    public WrenchDressingAuto(Alliance alliance) {
        this.alliance = alliance;

        if (alliance == Alliance.RED) {
            shootingPose = redShootingPose;
            offWallShoot = redOffWallShoot;
            cornerPose = redCornerPose;
            flowerBackup = redFlowerBackup;
            flowerIntake = redFlowerIntake;
            parkPose = redParkPose;
            parkPoseControl = redParkPoseControl;
        } else {
            shootingPose = PoseMirror.mirror(redShootingPose);
            offWallShoot = PoseMirror.mirror(redOffWallShoot);
            cornerPose = PoseMirror.mirror(redCornerPose);
            flowerBackup = PoseMirror.mirror(redFlowerBackup);
            flowerIntake = PoseMirror.mirror(redFlowerIntake);
            parkPose = PoseMirror.mirror(redParkPose);
            parkPoseControl = PoseMirror.mirror(redParkPoseControl);
        }

        intakeCorner = line(shootingPose, cornerPose).constant(cornerPose);
        toThirdShoot = line(cornerPose, offWallShoot).constant(shootingPose);
        prepareForFlower = line(shootingPose, flowerBackup).constant(flowerBackup);
        slamIntoFlower = line(flowerBackup, flowerIntake).constant(flowerIntake);
        backUp = line(flowerIntake, flowerBackup).constant(flowerBackup);
        toSecondShoot = line(flowerBackup, offWallShoot).constant(shootingPose);

        parkPath = curve(shootingPose, parkPoseControl, parkPose).heading(
                Interpolator.piecewise()
                        .until(0.5, constant(shootingPose))
                        .until(1.0, constant(parkPose))
        );
    }

    @Override
    public void init() {
        super.init();
        Alliance.color = alliance;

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
                        say("Start " + alliance + " Wrench Dressing Auto"),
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
