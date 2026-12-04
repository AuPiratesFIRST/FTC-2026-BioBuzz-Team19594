package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.AutoIntakeCommand;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

@TeleOp(name = "BioBuzz: Competition TeleOp", group = "TeleOp")
public class BioBuzzTeleOp extends RobotOpMode {
    private boolean automatedMode = false;

    @Override
    public void init() {
        // super.init() initializes robot, drivetrain, vision, and schedules periodic()
        super.init();

        // Handoff pose from Autonomous
        if (robot.drivetrain != null) {
            robot.drivetrain.usePreviousStartingPose();
        }

        // Default shoot-on-the-move modes
        if (robot.turret != null) {
            robot.turret.setMode(Turret.Mode.AUTO_AIM);
        }
        if (robot.flywheel != null) {
            robot.flywheel.setMode(Flywheel.Mode.VELOCITY);
        }
    }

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
        // Standard Pedro TeleOp start
    }

    @Override
    public void loop() {
        // 1. Trigger Automated Intake (Hold A to snap to pollen)
        if (gamepad1.a && !automatedMode) {
            automatedMode = true;
            schedule(new AutoIntakeCommand(robot.drivetrain, robot.vision));
        }

        // 2. Manual Cancel or Auto-Completion
        // If B is pressed or the follower finished its path, return to manual
        if (gamepad1.b || (automatedMode && robot.drivetrain != null && !robot.drivetrain.follower.isBusy())) {
            if (automatedMode) {
                automatedMode = false;
            }
        }

        // 3. Manual Drive (Only runs when NOT in automatedMode)
        if (!automatedMode && robot.drivetrain != null) {
            robot.drivetrain.arcadeDrive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    true // Robot Centric
            );
        }

        // 4. Manual Intake Control (Right Bumper = INTAKE, Left Bumper = REVERSE)
        if (robot.intake != null) {
            if (gamepad1.right_bumper) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(0.5);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(0.5);
            } else if (gamepad1.left_bumper) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(-1.0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(-1.0);
            } else if (!automatedMode && (gamepad1.right_trigger <= 0.3 && !gamepad1.x)) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(0);
            }
        }

        // 5. Synchronized Burst Fire (Right Trigger / X button)
        if ((gamepad1.right_trigger > 0.3 || gamepad1.x) && robot.scoring != null) {
            schedule(robot.scoring.fireBurstCommand());
        }

        // 6. Corbicula Flower Intake Control (D-Pad Up = UP, D-Pad Down = DOWN)
        if (gamepad1.dpad_up && robot.corbicula != null) {
            robot.corbicula.up();
        } else if (gamepad1.dpad_down && robot.corbicula != null) {
            robot.corbicula.down();
        }

        // 7. Blocker Manual Override
        if ((gamepad1.right_trigger > 0.3 || gamepad1.x) && robot.blocker != null) {
            robot.blocker.unblock();
        } else if (robot.blocker != null && !automatedMode) {
            if (robot.scoring == null || !robot.scoring.readyToFire()) {
                robot.blocker.block();
            }
        }

        // Diagnostics
        telemetry.addData("Alliance Color", org.firstinspires.ftc.teamcode.robot.Alliance.color);
        telemetry.addData("Drive Mode", automatedMode ? "DYNAMIC PATHING" : "MANUAL DRIVE");
        telemetry.addData("Blocker State", robot.blocker != null ? (robot.blocker.isBlocked() ? "BLOCKED" : "UNBLOCKED") : "N/A");
        telemetry.addData("Corbicula State", robot.corbicula != null ? (robot.corbicula.isUp() ? "UP" : "DOWN") : "N/A");
        telemetry.addData("Target Locked", robot.vision != null && robot.vision.getBestTarget() != null);

        // Essential: execute scheduler (handles periodic localization & telemetry)
        super.loop();
    }
}
