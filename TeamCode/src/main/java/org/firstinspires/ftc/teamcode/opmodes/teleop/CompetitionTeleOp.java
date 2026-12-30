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
    private boolean lastA2 = false;
    private boolean lastB2 = false;
    private boolean lastX2 = false;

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
            robot.flywheel.setMode(Flywheel.Mode.OFF);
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

        // 1. Toggle Field-Centric vs Robot-Centric Driving (Gamepad 1 Y / Triangle)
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

        // 3. Toggle Pollen-Only Mode (Gamepad 2 Y / Triangle)
        if (gamepad2.y && !lastY2) {
            pollenOnlyMode = !pollenOnlyMode;
            if (robot.dualSensorIntake != null) {
                robot.dualSensorIntake.setOverCenterLocked(pollenOnlyMode);
            }
            gamepad2.rumble(400);
        }
        lastY2 = gamepad2.y;

        // 4. Manual Intake Control (Right Bumper = INTAKE, Left Bumper = REVERSE)
        boolean intakeOn = gamepad2.right_bumper || gamepad1.right_bumper;
        boolean intakeReverse = gamepad2.left_bumper || gamepad1.left_bumper;

        if (robot.intake != null) {
            if (intakeOn) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(1.0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(1.0);
            } else if (intakeReverse) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(-1.0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(-1.0);
            } else if (gamepad1.right_trigger <= 0.3 && gamepad2.right_trigger <= 0.3) {
                if (robot.intake.lower.motor != null) robot.intake.lower.motor.setPower(0);
                if (robot.intake.upper.motor != null) robot.intake.upper.motor.setPower(0);
            }
        }

        // 5. Synchronized Burst Fire (Gamepad 2 Right Trigger / Gamepad 1 Right Trigger)
        boolean fireRequested = (gamepad2.right_trigger > 0.3 || gamepad1.right_trigger > 0.3);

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
        } else {
            if (robot.blocker != null) robot.blocker.block();
        }

        // 6. Corbicula Flower Mechanism (Gamepad 2 Left Trigger / D-Pad Up = DOWN, D-Pad Down = UP)
        if (robot.corbicula != null) {
            if (gamepad2.left_trigger > 0.3 || gamepad1.left_trigger > 0.3) {
                robot.corbicula.down();
            } else if (gamepad2.dpad_up) {
                robot.corbicula.down();
            } else if (gamepad2.dpad_down) {
                robot.corbicula.up();
            }
        }

        // 7. Turret Nudge Controls (Gamepad 2 D-Pad Left / Right)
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

        // 8. Field Relocalization Shortcuts (Gamepad 2 A / B / X Buttons)
        if (gamepad2.a && !lastA2) {
            relocalize(new Pose(6.15, 7.28, Math.PI / 2));
        }
        if (gamepad2.b && !lastB2) {
            relocalize(new Pose(83.755, 5.6, Math.PI));
        }
        if (gamepad2.x && !lastX2) {
            relocalize(new Pose(39.25, 79.2, 0));
        }
        lastA2 = gamepad2.a;
        lastB2 = gamepad2.b;
        lastX2 = gamepad2.x;

        // Telemetry Readout with REV PS4 Gamepad Button Labels
        telemetry.addLine("=== REV PS4 GAMEPAD CONTROLS ===");
        telemetry.addData("Alliance Color", Alliance.color);

        if (robot.drivetrain != null && robot.drivetrain.getPose() != null) {
            telemetry.addData("Robot Heading", "%.1f°", Math.toDegrees(robot.drivetrain.getPose().heading()));
        }

        if (robot.turret != null) {
            telemetry.addData("Turret Heading", "%.1f°", robot.turret.getAngleDegrees());
        }

        telemetry.addData("Drive Orientation", robotCentric ? "ROBOT-CENTRIC (G1 Triangle/Y)" : "FIELD-CENTRIC (G1 Triangle/Y)");
        telemetry.addData("Hood Mode", pollenOnlyMode ? "POLLEN ONLY (G2 Triangle/Y -> Locked 0.00)" : "BOTH ELEMENTS (G2 Triangle/Y -> Retracted 0.57)");
        telemetry.addData("Blocker State", robot.blocker != null ? (robot.blocker.isBlocked() ? "BLOCKED" : "UNBLOCKED (Right Trigger)") : "N/A");
        telemetry.addData("Corbicula State", robot.corbicula != null ? (robot.corbicula.isUp() ? "UP" : "DOWN (Left Trigger / D-Pad)") : "N/A");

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

    private void relocalize(Pose pose) {
        if (robot.drivetrain != null && robot.drivetrain.follower != null) {
            robot.drivetrain.follower.setPose(pose);
            gamepad1.rumble(500);
            gamepad2.rumble(500);
        }
    }
}
