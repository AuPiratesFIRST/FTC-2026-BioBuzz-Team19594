package org.firstinspires.ftc.teamcode.opmodes.Auto.Red;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

@Autonomous(name = "BioBuzz: Red Left Park Auto", group = "Red Auto")
public class RedLeftParkAuto extends RobotOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(7.86, 133.4, -90);
    private final Pose park = poseFactory.of(12, 125, -90);

    @Override
    public void init() {
        super.init();
        Alliance.color = Alliance.RED;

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
                            robot.drivetrain.followPath(line(start, park).constant(3 * Math.PI / 2))
                    )
            );
        }
    }
}
