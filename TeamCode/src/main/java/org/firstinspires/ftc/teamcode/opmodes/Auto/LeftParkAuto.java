package org.firstinspires.ftc.teamcode.opmodes.Auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.math.PoseMirror;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

public abstract class LeftParkAuto extends RobotOpMode {

    protected final Alliance alliance;
    protected final PoseFactory poseFactory = PoseFactory.degrees();

    protected final Pose redStart = poseFactory.of(7.86, 133.4, -90);
    protected final Pose redPark = poseFactory.of(12, 125, -90);

    protected final Pose start;
    protected final Pose park;

    public LeftParkAuto(Alliance alliance) {
        this.alliance = alliance;

        if (alliance == Alliance.RED) {
            start = redStart;
            park = redPark;
        } else {
            start = PoseMirror.mirror(redStart);
            park = PoseMirror.mirror(redPark);
        }
    }

    @Override
    public void init() {
        super.init();
        Alliance.color = alliance;

        if (robot.turret != null) {
            robot.turret.setTurretAngle(0);
        }
    }

    @Override
    public void start() {
        if (robot.drivetrain != null) {
            robot.drivetrain.follower.setPose(start);
            schedule(
                    sequential(
                            com.pedropathing.ivy.commands.Commands.instant(() -> {
                                if (robot.flywheel != null) robot.flywheel.activate();
                                if (robot.turret != null) robot.turret.setMode(org.firstinspires.ftc.teamcode.subsystems.turret.Turret.Mode.AUTO_AIM);
                                if (robot.blocker != null) robot.blocker.block();
                            }),
                            robot.scoring.fireBurstCommand(),
                            robot.drivetrain.followPath(line(start, park).constant(start.heading()))
                    )
            );
        }
    }
}
