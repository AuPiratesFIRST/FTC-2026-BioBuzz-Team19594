package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;

/**
 * Diagnostic OpMode for testing Lower Intake and Upper Intake motors independently.
 *
 * Controls:
 * - Right Bumper: Lower Intake Forward / Off
 * - Left Bumper: Lower Intake Reverse / Off
 * - Right Trigger: Upper Intake Forward / Off
 * - Left Trigger: Upper Intake Reverse / Off
 */
@Config("IntakeTest")
@TeleOp(name = "Test: Intake Motors", group = "Diagnostics")
public class IntakeTestOpMode extends OpMode {

    public static double LOWER_INTAKE_POWER = 0.5;
    public static double UPPER_INTAKE_POWER = 0.5;

    private Intake intake;

    @Override
    public void init() {
        try {
            intake = new Intake(hardwareMap);
        } catch (Exception e) {
            telemetry.addData("Error", "Failed to initialize Intake: " + e.getMessage());
        }

        telemetry.addData("Status", "Intake Test OpMode Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (intake == null) return;

        // Lower Intake Controls
        if (intake.lower.motor != null) {
            if (gamepad1.right_bumper) {
                intake.lower.motor.setPower(LOWER_INTAKE_POWER);
            } else if (gamepad1.left_bumper) {
                intake.lower.motor.setPower(-LOWER_INTAKE_POWER);
            } else if (gamepad1.right_trigger <= 0.3 && gamepad1.left_trigger <= 0.3) {
                intake.lower.motor.setPower(0);
            }
        }

        // Upper Intake Controls
        if (intake.upper.motor != null) {
            if (gamepad1.right_trigger > 0.3) {
                intake.upper.motor.setPower(UPPER_INTAKE_POWER);
            } else if (gamepad1.left_trigger > 0.3) {
                intake.upper.motor.setPower(-UPPER_INTAKE_POWER);
            } else if (!gamepad1.right_bumper && !gamepad1.left_bumper) {
                intake.upper.motor.setPower(0);
            }
        }

        // Update intake
        intake.periodic();

        // Readouts
        double lowerPower = (intake.lower.motor != null) ? intake.lower.motor.getPower() : 0.0;
        double upperPower = (intake.upper.motor != null) ? intake.upper.motor.getPower() : 0.0;
        double lowerAmps = intake.lower.getCurrent();
        double upperAmps = intake.upper.getCurrent();

        telemetry.addLine("=== INTAKE MOTORS DIAGNOSTICS ===");
        telemetry.addData("Lower Intake Power", "%.2f (Current: %.2f A)", lowerPower, lowerAmps);
        telemetry.addData("Upper Intake Power", "%.2f (Current: %.2f A)", upperPower, upperAmps);

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("Right Bumper: Lower Intake Forward | Left Bumper: Lower Intake Reverse");
        telemetry.addLine("Right Trigger: Upper Intake Forward | Left Trigger: Upper Intake Reverse");
    }
}
