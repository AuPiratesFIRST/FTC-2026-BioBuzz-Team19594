package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.util.VelocityCompensationCalculator;

import dev.nextftc.units.Units;

@TeleOp(name = "BioBuzz: Tuning TeleOp", group = "Tuning")
@Config("Tuning")
public class TuningTeleOp extends RobotOpMode {
    public static double flywheelTargetRps = 30;
    public static double upperIntakePower = 0.5;
    public static double lowerIntakePower = 1.0;
    public static double turretDegrees = 0;
    public static boolean autoAim = true;

    private boolean lastLeftBumper = false;
    private boolean lastTriangle = false;

    @Override
    public void init() {
        super.init();
    }

    @Override
    public void loop() {
        super.loop();

        if (robot.drivetrain != null) {
            robot.drivetrain.drive(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    -gamepad1.right_stick_x
            );
        }

        // Lower Intake
        if (robot.intake != null && robot.intake.lower.motor != null) {
            if (gamepad1.right_bumper) {
                robot.intake.lower.motor.setPower(lowerIntakePower);
            } else {
                robot.intake.lower.motor.setPower(0);
            }
        }

        // Flywheel Toggle & Target
        if (robot.flywheel != null) {
            if (gamepad1.left_bumper && !lastLeftBumper) {
                robot.flywheel.toggle();
            }
            lastLeftBumper = gamepad1.left_bumper;
            robot.flywheel.setPower(Units.RotationsPerSecond.of(flywheelTargetRps));
        }

        // Upper Intake
        if (robot.intake != null && robot.intake.upper.motor != null) {
            if (gamepad1.right_trigger > 0.3) {
                robot.intake.upper.motor.setPower(upperIntakePower);
            } else {
                robot.intake.upper.motor.setPower(0);
            }
        }

        // Corbicula
        if (robot.corbicula != null) {
            if (gamepad1.left_trigger > 0.3) {
                robot.corbicula.down();
            } else {
                robot.corbicula.up();
            }
        }

        // Turret Toggle & AutoAim
        if (robot.turret != null) {
            if (gamepad1.triangle && !lastTriangle) {
                robot.turret.toggle();
            }
            lastTriangle = gamepad1.triangle;

            if (autoAim && robot.drivetrain != null) {
                double targetRad = VelocityCompensationCalculator.getTurretAngle();
                robot.turret.setTurretAngle(targetRad);
            } else if (robot.drivetrain != null) {
                double headingDeg = Math.toDegrees(robot.drivetrain.getPose().heading());
                robot.turret.setTargetDegrees(turretDegrees - headingDeg);
            }
        }

        // Telemetry
        telemetry.addData("Flywheel Target (RPS)", flywheelTargetRps);
        telemetry.addData("Turret Target (Deg)", turretDegrees);
        telemetry.addData("Auto Aim Active", autoAim);
    }
}
