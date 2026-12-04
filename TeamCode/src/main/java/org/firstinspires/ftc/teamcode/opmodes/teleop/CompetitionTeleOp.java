package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

@TeleOp(name = "BioBuzz: Competition TeleOp (Full)", group = "Competition")
public class CompetitionTeleOp extends RobotOpMode {

    private boolean lastDLeft = false;
    private boolean lastDRight = false;
    private boolean lastCircle = false;
    private boolean lastCross = false;
    private boolean lastTriangle = false;

    @Override
    public void init_loop() {
        super.init_loop();
        if (gamepad1.x || gamepad2.x) {
            org.firstinspires.ftc.teamcode.robot.Alliance.color = org.firstinspires.ftc.teamcode.robot.Alliance.RED;
        } else if (gamepad1.b || gamepad2.b) {
            org.firstinspires.ftc.teamcode.robot.Alliance.color = org.firstinspires.ftc.teamcode.robot.Alliance.BLUE;
        }
        telemetry.addData("Alliance Color", "%s (Press X=RED, B=BLUE to change)", org.firstinspires.ftc.teamcode.robot.Alliance.color);
    }

    @Override
    public void start() {
        super.start();
        if (robot.flywheel != null) robot.flywheel.activate();
        if (robot.intake != null && robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(0.5);
        if (robot.turret != null) robot.turret.setMode(Turret.Mode.AUTO_AIM);
    }

    @Override
    public void loop() {
        if (robot.drivetrain != null) {
            robot.drivetrain.arcadeDrive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    true // Robot-centric mode for pure turning without unwanted translation
            );
        }

        // Intake Controls (Right Bumper = INTAKE, Left Bumper = REVERSE)
        if (robot.intake != null) {
            if (gamepad1.right_bumper) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(0.5);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(0.5);
            } else if (gamepad1.left_bumper) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(-1.0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(-1.0);
            } else if (gamepad1.right_trigger <= 0.3 && !gamepad1.x) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(0);
            }
        }

        // Shooting / Fire Controls (Right Trigger > 0.3 or X button)
        if (gamepad1.right_trigger > 0.3 || gamepad1.x) {
            if (robot.flywheel != null) robot.flywheel.activate();
            if (robot.blocker != null) robot.blocker.unblock();
            if (robot.intake != null) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(0.5);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(0.5);
            }
            if (robot.scoring != null) {
                com.pedropathing.ivy.Scheduler.schedule(robot.scoring.fireBurstCommand());
            }
        } else {
            if (robot.blocker != null) robot.blocker.block();
        }

        // Corbicula Flower Intake Control
        if (robot.corbicula != null) {
            if (gamepad1.left_trigger > 0.3) {
                robot.corbicula.down();
            } else {
                robot.corbicula.up();
            }
        }

        // Turret Nudge Controls (Gamepad 2)
        if (robot.turret != null) {
            if (gamepad2.dpad_left && !lastDLeft) {
                robot.turret.moveLeft();
            }
            if (gamepad2.dpad_right && !lastDRight) {
                robot.turret.moveRight();
            }
        }
        lastDLeft = gamepad2.dpad_left;
        lastDRight = gamepad2.dpad_right;

        // Field Relocalization Shortcuts (Gamepad 2)
        if (gamepad2.circle && !lastCircle) {
            relocalize(new Pose(83.755, 5.6, Math.PI));
        }
        if (gamepad2.cross && !lastCross) {
            relocalize(new Pose(6.15, 7.28, Math.PI / 2));
        }
        if (gamepad2.triangle && !lastTriangle) {
            relocalize(new Pose(39.25, 79.2, 0));
        }
        lastCircle = gamepad2.circle;
        lastCross = gamepad2.cross;
        lastTriangle = gamepad2.triangle;

        // Telemetry Readout
        telemetry.addData("Alliance Color", org.firstinspires.ftc.teamcode.robot.Alliance.color);
        telemetry.addData("Turret Mode", robot.turret != null ? robot.turret.getMode() : "N/A");
        telemetry.addData("Corbicula State", robot.corbicula != null ? (robot.corbicula.isUp() ? "UP" : "DOWN") : "N/A");
        telemetry.addData("Blocker State", robot.blocker != null ? (robot.blocker.isBlocked() ? "BLOCKED" : "UNBLOCKED") : "N/A");
        if (robot.dualSensorIntake != null) {
            telemetry.addData("Queued Balls", robot.dualSensorIntake.getQueuedBallCount());
            telemetry.addData("Staged Element", robot.dualSensorIntake.getStagedBall());
        }

        super.loop();
    }

    private void relocalize(Pose pose) {
        if (robot.drivetrain != null && robot.drivetrain.follower != null) {
            robot.drivetrain.follower.setPose(pose);
            gamepad1.rumble(500);
            gamepad2.rumble(500);
        }
    }
}
