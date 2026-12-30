package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

@TeleOp(name = "BioBuzz: Competition TeleOp", group = "TeleOp")
public class BioBuzzTeleOp extends RobotOpMode {
    private boolean robotCentric = true;
    private boolean pollenOnlyMode = false;

    private boolean lastY1 = false;
    private boolean lastY2 = false;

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

        // 2. Camera Auto-Intake (Commented out for competition safety)
        /*
        if (gamepad1.a) {
            schedule(new AutoIntakeCommand(robot.drivetrain, robot.vision));
        }
        */

        // 3. Driver Stick Controls (Robot-Centric vs Field-Centric)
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

        // 4. Toggle Pollen-Only Mode (Gamepad 2 Y Button)
        if (gamepad2.y && !lastY2) {
            pollenOnlyMode = !pollenOnlyMode;
            if (robot.dualSensorIntake != null) {
                robot.dualSensorIntake.setOverCenterLocked(pollenOnlyMode);
            }
            gamepad2.rumble(400);
        }
        lastY2 = gamepad2.y;

        // 5. Manual Intake Control (Operator Gamepad 2 Right/Left Bumpers or Gamepad 1 fallback)
        boolean intakeOn = gamepad2.right_bumper || gamepad1.right_bumper;
        boolean intakeReverse = gamepad2.left_bumper || gamepad1.left_bumper;

        if (robot.intake != null) {
            if (intakeOn) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(1.0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(1.0);
            } else if (intakeReverse) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(-1.0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(-1.0);
            } else if (gamepad1.right_trigger <= 0.3 && gamepad2.right_trigger <= 0.3 && !gamepad1.x && !gamepad2.x) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(0);
            }
        }

        // 6. Synchronized Burst Fire (Gamepad 2 Right Trigger / X or Gamepad 1 fallback)
        boolean fireRequested = (gamepad2.right_trigger > 0.3 || gamepad2.x || gamepad1.right_trigger > 0.3 || gamepad1.x);

        if (fireRequested) {
            if (robot.flywheel != null) robot.flywheel.activate();
            if (robot.blocker != null) robot.blocker.unblock();
            if (robot.intake != null) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(1.0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(1.0);
            }
            if (robot.scoring != null) {
                schedule(robot.scoring.fireBurstCommand());
            }
        } else if (robot.blocker != null) {
            robot.blocker.block();
        }

        // 7. Corbicula Flower Mechanism (Gamepad 2 D-Pad / Triggers)
        if (robot.corbicula != null) {
            if (gamepad2.dpad_up || gamepad2.left_trigger > 0.3) {
                robot.corbicula.down();
            } else if (gamepad2.dpad_down) {
                robot.corbicula.up();
            }
        }

        // Diagnostics
        telemetry.addData("Alliance Color", Alliance.color);

        if (robot.drivetrain != null && robot.drivetrain.getPose() != null) {
            double robotHeadingDeg = Math.toDegrees(robot.drivetrain.getPose().heading());
            telemetry.addData("Robot Heading", "%.1f°", robotHeadingDeg);
        }

        if (robot.turret != null) {
            telemetry.addData("Turret Heading", "%.1f° (Target: %.1f°)",
                    robot.turret.getAngleDegrees(), robot.turret.getTargetDegrees());
        }

        telemetry.addData("Drive Orientation", robotCentric ? "ROBOT-CENTRIC (G1 Y to switch)" : "FIELD-CENTRIC (G1 Y to switch)");
        telemetry.addData("Pollen-Only Mode", pollenOnlyMode ? "ACTIVE (Locked Over-Center)" : "OFF (Auto-Classify)");
        telemetry.addData("Blocker State", robot.blocker != null ? (robot.blocker.isBlocked() ? "BLOCKED" : "UNBLOCKED") : "N/A");
        telemetry.addData("Corbicula State", robot.corbicula != null ? (robot.corbicula.isUp() ? "UP" : "DOWN") : "N/A");

        // Flywheel Velocity Diagnostics
        if (robot.flywheel != null) {
            dev.nextftc.units.measuretypes.AngularVelocity targetVel = robot.flywheel.getTargetAngularVelocity();
            dev.nextftc.units.measuretypes.AngularVelocity currentVel = robot.flywheel.getCurrentAngularVel();

            double targetRps = (targetVel != null) ? targetVel.into(dev.nextftc.units.Units.RotationsPerSecond) : 0.0;
            double currentRps = (currentVel != null) ? currentVel.into(dev.nextftc.units.Units.RotationsPerSecond) : 0.0;

            double targetRpm = targetRps * 60.0;
            double currentRpm = currentRps * 60.0;
            double errorRpm = targetRpm - currentRpm;
            double errorRps = targetRps - currentRps;

            telemetry.addData("Flywheel Target", "%.0f RPM (%.1f RPS)", targetRpm, targetRps);
            telemetry.addData("Flywheel Actual", "%.0f RPM (%.1f RPS)", currentRpm, currentRps);
            telemetry.addData("Flywheel Error", "%.0f RPM (%.1f RPS)", errorRpm, errorRps);
            telemetry.addData("Flywheel Status", robot.flywheel.isReady() ? "READY TO FIRE" : "SPINNING UP");
        }

        super.loop();
    }
}
