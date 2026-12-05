package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

@TeleOp(name = "BioBuzz: Competition TeleOp (Full)", group = "Competition")
public class CompetitionTeleOp extends RobotOpMode {

    private boolean robotCentric = true;
    private boolean pollenOnlyMode = false;

    private boolean lastY1 = false;
    private boolean lastY2 = false;
    private boolean lastDLeft = false;
    private boolean lastDRight = false;
    private boolean lastCircle = false;
    private boolean lastCross = false;
    private boolean lastTriangle = false;

    @Override
    public void init() {
        super.init();

        if (robot.drivetrain != null) {
            robot.drivetrain.usePreviousStartingPose();
        }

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
            Alliance.color = Alliance.RED;
        } else if (gamepad1.b || gamepad2.b) {
            Alliance.color = Alliance.BLUE;
        }
        telemetry.addData("Alliance Color", "%s (Press X=RED, B=BLUE to change)", Alliance.color);
    }

    @Override
    public void start() {
        super.start();
        if (robot.flywheel != null) robot.flywheel.activate();
    }

    @Override
    public void loop() {
        // === GAMEPAD 1 (DRIVER) CONTROLS ===

        // 1. Toggle Field-Centric vs Robot-Centric Driving (Gamepad 1 Y Button)
        if (gamepad1.y && !lastY1) {
            robotCentric = !robotCentric;
            gamepad1.rumble(300);
        }
        lastY1 = gamepad1.y;

        // 2. Driver Stick Controls (Robot-Centric vs Field-Centric)
        if (robot.drivetrain != null) {
            if (robotCentric) {
                robot.drivetrain.arcadeDrive(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        -gamepad1.right_stick_x,
                        true
                );
            } else {
                robot.drivetrain.drive(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        -gamepad1.right_stick_x
                );
            }
        }


        // === GAMEPAD 2 (OPERATOR) CONTROLS ===

        // 3. Toggle Pollen-Only Mode (Gamepad 2 Y Button)
        if (gamepad2.y && !lastY2) {
            pollenOnlyMode = !pollenOnlyMode;
            if (robot.dualSensorIntake != null) {
                robot.dualSensorIntake.setOverCenterLocked(pollenOnlyMode);
            }
            gamepad2.rumble(400);
        }
        lastY2 = gamepad2.y;

        // 4. Manual Intake Control (Operator Gamepad 2 Right/Left Bumpers or Gamepad 1 fallback)
        boolean intakeOn = gamepad2.right_bumper || gamepad1.right_bumper;
        boolean intakeReverse = gamepad2.left_bumper || gamepad1.left_bumper;

        if (robot.intake != null) {
            if (intakeOn) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(0.5);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(0.5);
            } else if (intakeReverse) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(-1.0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(-1.0);
            } else if (gamepad1.right_trigger <= 0.3 && gamepad2.right_trigger <= 0.3 && !gamepad1.x && !gamepad2.x) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(0);
            }
        }

        // 5. Synchronized Burst Fire (Gamepad 2 Right Trigger / X or Gamepad 1 fallback)
        boolean fireRequested = (gamepad2.right_trigger > 0.3 || gamepad2.x || gamepad1.right_trigger > 0.3 || gamepad1.x);

        if (fireRequested && robot.scoring != null) {
            schedule(robot.scoring.fireBurstCommand());
        }

        // 6. Corbicula Flower Mechanism (Gamepad 2 D-Pad / Triggers)
        if (robot.corbicula != null) {
            if (gamepad2.dpad_up || gamepad2.left_trigger > 0.3) {
                robot.corbicula.down();
            } else if (gamepad2.dpad_down) {
                robot.corbicula.up();
            }
        }

        // 7. Blocker Servo Unblock
        if (fireRequested && robot.blocker != null) {
            robot.blocker.unblock();
        } else if (robot.blocker != null) {
            if (robot.scoring == null || !robot.scoring.readyToFire()) {
                robot.blocker.block();
            }
        }

        // 8. Turret Nudge Controls (Gamepad 2)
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

        // 9. Field Relocalization Shortcuts (Gamepad 2)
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

        // Diagnostics
        telemetry.addData("Alliance Color", Alliance.color);
        telemetry.addData("Drive Orientation", robotCentric ? "ROBOT-CENTRIC (G1 Y to switch)" : "FIELD-CENTRIC (G1 Y to switch)");
        telemetry.addData("Pollen-Only Mode", pollenOnlyMode ? "ACTIVE (Locked Over-Center)" : "OFF (Auto-Classify)");
        telemetry.addData("Blocker State", robot.blocker != null ? (robot.blocker.isBlocked() ? "BLOCKED" : "UNBLOCKED") : "N/A");
        telemetry.addData("Corbicula State", robot.corbicula != null ? (robot.corbicula.isUp() ? "UP" : "DOWN") : "N/A");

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
