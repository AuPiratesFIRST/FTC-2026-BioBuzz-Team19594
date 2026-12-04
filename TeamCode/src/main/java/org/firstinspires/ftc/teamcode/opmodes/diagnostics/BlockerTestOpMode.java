package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.Blocker;

/**
 * Diagnostic OpMode for testing the Blocker servo open/close/reverse positions.
 *
 * Controls:
 * - A: Toggle Blocker (BLOCK vs UNBLOCK)
 * - B: Reverse / Swap Blocked and Unblocked Servo Positions
 * - D-Pad Up / Down: Step Active Servo Position ±0.05
 */
@Config("BlockerTest")
@TeleOp(name = "Test: Blocker Servo", group = "Diagnostics")
public class BlockerTestOpMode extends OpMode {

    private Blocker blocker;
    private double testPosition = 0.0;

    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastDUp = false;
    private boolean lastDDown = false;

    @Override
    public void init() {
        try {
            blocker = new Blocker(hardwareMap);
            testPosition = blocker.getPosition();
        } catch (Exception e) {
            telemetry.addData("Error", "Failed to initialize Blocker: " + e.getMessage());
        }

        telemetry.addData("Status", "Blocker Test OpMode Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (blocker == null) return;

        // A: Toggle BLOCK / UNBLOCK
        if (gamepad1.a && !lastA) {
            blocker.toggle();
            testPosition = blocker.getPosition();
        }

        // B: Reverse/Swap BLOCKED and UNBLOCKED positions
        if (gamepad1.b && !lastB) {
            double temp = Blocker.BLOCKED_POSITION;
            Blocker.BLOCKED_POSITION = Blocker.UNBLOCKED_POSITION;
            Blocker.UNBLOCKED_POSITION = temp;
            Blocker.CLOSED_POSITION = Blocker.BLOCKED_POSITION;
            Blocker.OPEN_POSITION = Blocker.UNBLOCKED_POSITION;

            // Re-apply current state
            if (blocker.isBlocked()) {
                blocker.block();
            } else {
                blocker.unblock();
            }
            testPosition = blocker.getPosition();
        }

        // D-Pad Up / Down: Adjust servo position directly
        if (gamepad1.dpad_up && !lastDUp) {
            testPosition = Range.clip(testPosition + 0.05, 0.0, 1.0);
            blocker.setPosition(testPosition);
        }
        if (gamepad1.dpad_down && !lastDDown) {
            testPosition = Range.clip(testPosition - 0.05, 0.0, 1.0);
            blocker.setPosition(testPosition);
        }

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;

        telemetry.addLine("=== BLOCKER SERVO DIAGNOSTICS ===");
        telemetry.addData("Blocker State", blocker.isBlocked() ? "BLOCKED (HOLDING)" : "UNBLOCKED (OPEN TO FIRE)");
        telemetry.addData("Current Servo Position", "%.2f", blocker.getPosition());
        telemetry.addData("BLOCKED_POSITION Constant", "%.2f", Blocker.BLOCKED_POSITION);
        telemetry.addData("UNBLOCKED_POSITION Constant", "%.2f", Blocker.UNBLOCKED_POSITION);

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("A: Toggle BLOCK / UNBLOCK | B: Reverse/Swap Servo Direction");
        telemetry.addLine("D-Pad Up/Down: Step Position ±0.05");
    }
}
