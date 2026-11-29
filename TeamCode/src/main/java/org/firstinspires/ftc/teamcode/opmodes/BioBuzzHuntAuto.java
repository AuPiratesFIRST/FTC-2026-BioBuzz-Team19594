package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.util.CameraCoordinateTransformer;
import org.firstinspires.ftc.teamcode.vision.BioBuzzFieldMappingPipeline;

@Autonomous(name = "BioBuzz: Infinite Pollen Hunt", group = "Competition")
public class BioBuzzHuntAuto extends RobotOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    @Override
    public void init() {
        super.init();

        Alliance.color = Alliance.BLUE;

        // Set starting position using PoseFactory (22, 122, 270 degrees)
        if (robot.drivetrain != null) {
            robot.drivetrain.follower.setPose(poseFactory.of(22, 122, 270));
        }

        // Initial hardware states
        if (robot.blocker != null) {
            robot.blocker.block();
        }
    }

    /**
     * Recommended Pedro 3 pattern: Method that builds and returns a Path dynamically.
     */
    public Path buildDynamicPollenPath(Pose robotPose, Pose targetPose) {
        Pose start = robotPose;
        Pose control = new Pose(targetPose.x() - 6, targetPose.y());
        Pose end = targetPose;

        return Paths.curve(start, control, end).constant(robotPose.heading());
    }

    /**
     * Logic for dynamic pathing to pollen.
     * Uses 'lazy' to generate the path only when ready to move.
     */
    private Command huntAndIntake() {
        return sequential(
                // 1. Wait until a target is visible in the pipeline
                waitUntil(() -> robot.vision != null && robot.vision.getBestTarget() != null),

                // 2. Generate and follow dynamic Bezier curve
                lazy(() -> {
                    if (robot.vision == null || robot.drivetrain == null) return instant(() -> {});
                    BioBuzzFieldMappingPipeline.PollenTarget target = robot.vision.getBestTarget();
                    Pose robotPose = robot.drivetrain.getPose();

                    // Convert screen pixels to field coordinates
                    Pose targetPose = CameraCoordinateTransformer.projectPixelToField(
                            target.bottomCenter,
                            robotPose
                    );
                    if (targetPose == null) return instant(() -> {});

                    Path dynamicPath = buildDynamicPollenPath(robotPose, targetPose);
                    return follow(robot.drivetrain.follower, dynamicPath);
                }),

                // 3. Brief wait to ensure the intake successfully swallows the pollen
                waitMs(200)
        );
    }

    @Override
    public void start() {
        schedule(
                sequential(
                        robot.intake.on(),                // Command to start intake
                        repeat(huntAndIntake(), 20)       // Search/Intake cycle (up to 20 times)
                )
        );
    }
}
