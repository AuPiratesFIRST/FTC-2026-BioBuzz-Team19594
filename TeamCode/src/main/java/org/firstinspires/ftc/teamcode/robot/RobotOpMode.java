package org.firstinspires.ftc.teamcode.robot;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

public abstract class RobotOpMode extends OpMode {
    protected Robot robot;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private double lastLoopTime = 0;
    public static double loopTimeMs = 0;
    public static double loopHz = 0;

    @Override
    public void init() {
        try {
            dev.nextftc.hardware.RobotController.INSTANCE.onOpModePreInit(this);
        } catch (Throwable ignored) {}

        Scheduler.reset();
        robot = new Robot(this);

        // Cap Driver Station telemetry transmission to 50ms so Bluetooth/Wi-Fi doesn't bottleneck the 200Hz loop
        telemetry.setMsTransmissionInterval(50);

        // Schedule all subsystem periodic Ivy commands together
        schedule(
                robot.drivetrain.periodic(),
                robot.vision.periodic(),
                robot.intake.command(),
                robot.flywheel.command(),
                robot.turret.command()
        );
        if (robot.flywheel != null) {
            robot.flywheel.setMode(org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel.Mode.OFF);
        }

        if (robot.dualSensorIntake != null) {
            schedule(robot.dualSensorIntake.command());
        }

        loopTimer.reset();
        lastLoopTime = loopTimer.seconds();
    }

    @Override
    public void init_loop() {
        if (robot != null) {
            robot.clearBulkCache();
            robot.periodic();
        }
        Scheduler.execute();
    }

    @Override
    public void loop() {
        double currentTime = loopTimer.seconds();
        double dt = currentTime - lastLoopTime;
        lastLoopTime = currentTime;

        if (dt > 0) {
            loopTimeMs = dt * 1000.0;
            loopHz = 1.0 / dt;
        }

        if (robot != null) {
            robot.clearBulkCache();
            robot.periodic();
        }

        Scheduler.execute();

        robot.telemetry.addData("Loop Rate", "%.1f ms (%.0f Hz)", loopTimeMs, loopHz);
        robot.telemetry.update();
    }

    @Override
    public void start() {
        if (robot != null && robot.dualSensorIntake != null) {
            robot.dualSensorIntake.preloadPollen(4);
        }

        if (robot != null && robot.drivetrain != null && robot.drivetrain.follower != null) {
            // Save starting pose when Autonomous/TeleOp starts
            org.firstinspires.ftc.teamcode.OpModeStorage.autonomousStartPose = robot.drivetrain.follower.pose();

            // In TeleOp, restore ending pose from Autonomous if available
            if (org.firstinspires.ftc.teamcode.OpModeStorage.autonomousEndPose != null 
                    && !org.firstinspires.ftc.teamcode.OpModeStorage.autonomousEndPose.equals(com.pedropathing.math.Pose.zero())) {
                robot.drivetrain.follower.setPose(org.firstinspires.ftc.teamcode.OpModeStorage.autonomousEndPose);
                robot.drivetrain.follower.update();
            }
        }
    }

    @Override
    public void stop() {
        if (robot != null && robot.drivetrain != null && robot.drivetrain.follower != null) {
            // Save ending pose when Autonomous/TeleOp stops
            org.firstinspires.ftc.teamcode.OpModeStorage.autonomousEndPose = robot.drivetrain.follower.pose();
            org.firstinspires.ftc.teamcode.subsystems.Drivetrain.localize(robot.drivetrain.follower.pose());
        }
    }
}
