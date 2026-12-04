package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

/**
 * Diagnostic OpMode to check absolute encoder pulse width, raw degrees, and motor encoder alignment.
 *
 * Controls:
 * - A (Gamepad 1): Cycle OctoQuad Channel (0-7)
 * - B (Gamepad 1): Zero Current Angle Offset
 * - D-Pad Left/Right: Step Offset Angle ±1°
 */
@Config("AbsoluteEncoderTest")
@TeleOp(name = "Test: Absolute Encoder & Angle", group = "Diagnostics")
public class AbsoluteEncoderTestOpMode extends OpMode {

    public static String OCTOQUAD_NAME = "OctoQuad";
    public static int CHANNEL = 0; // Channel on OctoQuad (0 to 7)
    public static double ZERO_OFFSET_DEGREES = 0.0;

    public static final double REV_ENCODER_MAX_US = 1024.0;
    public static final double DEGREES_PER_US = 360.0 / REV_ENCODER_MAX_US;

    private OctoQuad octoquad;
    private Turret turret;

    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastDLeft = false;
    private boolean lastDRight = false;

    @Override
    public void init() {
        try {
            octoquad = hardwareMap.get(OctoQuad.class, OCTOQUAD_NAME);
        } catch (Exception e1) {
            try {
                octoquad = hardwareMap.get(OctoQuad.class, "octoquad");
            } catch (Exception ignored) {}
        }

        try {
            turret = new Turret("turret");
        } catch (Exception ignored) {}

        telemetry.addData("Status", "Absolute Encoder Diagnostic Initialized");
        telemetry.addData("Target OctoQuad", OCTOQUAD_NAME);
        telemetry.addData("Channel", CHANNEL);
        telemetry.update();
    }

    @Override
    public void loop() {
        // A: Cycle Channel 0..7
        if (gamepad1.a && !lastA) {
            CHANNEL = (CHANNEL + 1) % 8;
        }

        // D-Pad Left / Right: Adjust zero offset
        if (gamepad1.dpad_left && !lastDLeft) {
            ZERO_OFFSET_DEGREES -= 1.0;
        }
        if (gamepad1.dpad_right && !lastDRight) {
            ZERO_OFFSET_DEGREES += 1.0;
        }

        lastA = gamepad1.a;
        lastDLeft = gamepad1.dpad_left;
        lastDRight = gamepad1.dpad_right;

        // Read Raw Pulse Width / Encoder Position from OctoQuad
        int rawPulseUs = 0;
        double rawDegrees = 0.0;
        double calibrated360 = 0.0;
        double calibratedSigned = 0.0;
        boolean validReading = false;

        if (octoquad != null) {
            try {
                rawPulseUs = octoquad.readSinglePosition_Caching(CHANNEL);
                if (rawPulseUs >= 1 && rawPulseUs <= 1025) {
                    validReading = true;
                    rawDegrees = rawPulseUs * DEGREES_PER_US;
                    calibrated360 = ((rawDegrees - ZERO_OFFSET_DEGREES) % 360.0 + 360.0) % 360.0;

                    calibratedSigned = calibrated360;
                    if (calibratedSigned > 180.0) {
                        calibratedSigned -= 360.0;
                    }
                }
            } catch (Exception ignored) {}
        }

        // B: Calibrate Zero Offset to current position
        if (gamepad1.b && !lastB && validReading) {
            ZERO_OFFSET_DEGREES = rawDegrees;
        }
        lastB = gamepad1.b;

        // Motor Encoder Angle for comparison
        double motorAngleDeg = (turret != null) ? turret.getAngleDegrees() : 0.0;
        double angleDifference = validReading ? (calibratedSigned - motorAngleDeg) : 0.0;

        // Telemetry Readout
        telemetry.addLine("=== ABSOLUTE ENCODER DIAGNOSTICS ===");
        telemetry.addData("OctoQuad Hardware", octoquad != null ? "CONNECTED" : "NOT FOUND (Check name 'OctoQuad')");
        telemetry.addData("Active Channel", "%d (Press A to cycle 0-7)", CHANNEL);
        telemetry.addData("Valid Pulse Signal", validReading ? "YES" : "NO / INVALID PULSE");

        if (validReading) {
            telemetry.addData("Raw Pulse Width (us)", "%d us", rawPulseUs);
            telemetry.addData("Raw Uncalibrated Angle", "%.2f°", rawDegrees);
            telemetry.addData("Calibrated Angle (0 to 360°)", "%.2f°", calibrated360);
            telemetry.addData("Calibrated Signed Angle (-180 to +180°)", "%.2f°", calibratedSigned);
            telemetry.addData("Zero Offset", "%.2f° (Press B to set zero, D-Pad Left/Right ±1°)", ZERO_OFFSET_DEGREES);
        } else {
            telemetry.addLine("\n⚠️ No valid pulse width detected on this channel.");
            telemetry.addLine("Make sure REV Thru-Bore encoder PWM wire is plugged into OctoQuad!");
        }

        telemetry.addLine("\n=== MOTOR VS ABSOLUTE COMPARISON ===");
        telemetry.addData("Motor Encoder Angle", "%.2f°", motorAngleDeg);
        if (validReading) {
            telemetry.addData("Absolute vs Motor Delta", "%.2f°", angleDifference);
        }

        telemetry.addLine("\n=== CONTROLS ===");
        telemetry.addLine("A: Cycle OctoQuad Channel | B: Set Current Position as 0° Zero");
        telemetry.addLine("D-Pad Left/Right: Step Zero Offset ±1°");
    }
}
