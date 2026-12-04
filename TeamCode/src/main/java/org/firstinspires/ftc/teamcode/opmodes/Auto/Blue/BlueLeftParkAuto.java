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

@Autonomous(name = "BioBuzz: Blue Left Park Auto", group = "Blue Auto")
public class BlueLeftParkAuto extends RobotOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose redStart = poseFactory.of(7.86, 133.4, -90);
    private final Pose redPark = poseFactory.of(12, 125, -90);

    private final Pose start = PoseMirror.mirror(redStart);
    private final Pose park = PoseMirror.mirror(redPark);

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
                            robot.drivetrain.followPath(line(start, park).constant(start.heading()))
                    )
            );
        }
    }
}
