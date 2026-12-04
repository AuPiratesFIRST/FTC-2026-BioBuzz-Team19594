package org.firstinspires.ftc.teamcode.opmodes.Auto.Blue;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.math.PoseMirror;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

@Autonomous(name = "BioBuzz: Blue Left Wait Auto", group = "Blue Auto")
public class BlueLeftWaitAuto extends RobotOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose redStart = poseFactory.of(6.15, 141.5 - 7.28, -90);
    private final Pose redPath1 = poseFactory.of(12, 114, -90);

    private final Pose start = PoseMirror.mirror(redStart);
    private final Pose path1 = PoseMirror.mirror(redPath1);

    @Override
    public void init() {
        super.init();
        Alliance.color = Alliance.BLUE;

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
                            robot.drivetrain.followPath(line(start, path1).constant(start.heading()))
                    )
            );
        }
    }
}
