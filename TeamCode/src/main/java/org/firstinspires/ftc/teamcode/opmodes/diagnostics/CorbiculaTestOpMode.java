package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.Corbicula;

/**
 * Diagnostic OpMode for testing the Corbicula flower intake deployment servo positions.
 *
 * Controls:
 * - A: Toggle Corbicula (UP vs DOWN)
 * - B: Reverse / Swap Up and Down Servo Positions
 * - D-Pad Up / Down: Step Active Servo Position ±0.05
 */
@Config("CorbiculaTest")
@TeleOp(name = "Test: Corbicula Servo", group = "Diagnostics")
public class CorbiculaTestOpMode extends OpMode {

    private Corbicula corbicula;
    private double testPosition = 0.0;

    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastDUp = false;
    private boolean lastDDown = false;

    @Override
    public void init() {
        try {
            corbicula = new Corbicula(hardwareMap);
            testPosition = corbicula.getPosition();
        } catch (Exception e) {
            telemetry.addData("Error", "Failed to initialize Corbicula: " + e.getMessage());
        }

        telemetry.addData("Status", "Corbicula Test OpMode Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (corbicula == null) return;

        // A: Toggle UP / DOWN
        if (gamepad1.a && !lastA) {
            corbicula.toggle();
            testPosition = corbicula.getPosition();
        }

        // B: Reverse/Swap UP and DOWN positions
        if (gamepad1.b && !lastB) {
            double temp = Corbicula.UP_POSITION;
            Corbicula.UP_POSITION = Corbicula.DOWN_POSITION;
            Corbicula.DOWN_POSITION = temp;

            // Re-apply current state
            if (corbicula.isUp()) {
                corbicula.up();
            } else {
                corbicula.down();
            }
            testPosition = corbicula.getPosition();
        }

        // D-Pad Up / Down: Adjust servo position directly
        if (gamepad1.dpad_up && !lastDUp) {
            testPosition = Range.clip(testPosition + 0.05, 0.0, 1.0);
            corbicula.setPosition(testPosition);
        }
        if (gamepad1.dpad_down && !lastDDown) {
            testPosition = Range.clip(testPosition - 0.05, 0.0, 1.0);
            corbicula.setPosition(testPosition);
        }

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;

        telemetry.addLine("=== CORBICULA FLOWER INTAKE DIAGNOSTICS ===");
        telemetry.addData("Corbicula State", corbicula.isUp() ? "UP (RETRACTED)" : "DOWN (DEPLOYED FOR FLOWER)");
        telemetry.addData("Current Servo Position", "%.2f", corbicula.getPosition());
        telemetry.addData("UP_POSITION Constant", "%.2f", Corbicula.UP_POSITION);
        telemetry.addData("DOWN_POSITION Constant", "%.2f", Corbicula.DOWN_POSITION);

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("A: Toggle UP / DOWN | B: Reverse/Swap Servo Direction");
        telemetry.addLine("D-Pad Up/Down: Step Position ±0.05");
    }
}
