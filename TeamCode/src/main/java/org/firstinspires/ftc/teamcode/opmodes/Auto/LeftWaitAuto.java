package org.firstinspires.ftc.teamcode.opmodes.Auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.math.PoseMirror;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

public abstract class LeftWaitAuto extends RobotOpMode {

    protected final Alliance alliance;
    protected final PoseFactory poseFactory = PoseFactory.degrees();

    protected final Pose redStart = poseFactory.of(6.15, 141.5 - 7.28, -90);
    protected final Pose redPath1 = poseFactory.of(12, 114, -90);

    protected final Pose start;
    protected final Pose path1;

    public LeftWaitAuto(Alliance alliance) {
        this.alliance = alliance;

        if (alliance == Alliance.RED) {
            start = redStart;
            path1 = redPath1;
        } else {
            start = PoseMirror.mirror(redStart);
            path1 = PoseMirror.mirror(redPath1);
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
                            robot.drivetrain.followPath(line(start, path1).constant(start.heading()))
                    )
            );
        }
    }
}
