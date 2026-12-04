package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;

import android.util.Size;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.ClassFactory;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.vision.AprilTagNavigator;
import org.firstinspires.ftc.teamcode.vision.BioBuzzFieldMappingPipeline;
import org.firstinspires.ftc.teamcode.vision.OpenCvPipelineAdapter;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * Single VisionPortal owning the webcam. Hosts both AprilTagProcessor
 * (wrapped in logic via AprilTagNavigator) and the BioBuzz pollen pipeline.
 * Only one is active at a time via setProcessorEnabled — camera is opened once.
 */
public class VisionSubsystem {

    public enum Mode { APRIL_TAG, BIO_BUZZ }

    private static final double CAMERA_HEIGHT = 9.375;
    private static final double CAMERA_Y_OFFSET = 9.0;

    private final VisionPortal visionPortal;
    private final AprilTagProcessor aprilTag;
    private final AprilTagNavigator aprilTagNavigator;
    private final BioBuzzFieldMappingPipeline bioBuzzPipeline;
    private final OpenCvPipelineAdapter bioBuzzAdapter;
    private Mode currentMode;

    public VisionSubsystem(Robot robot) {
        this(robot, robot != null ? robot.drivetrain : null, Mode.BIO_BUZZ);
    }

    public VisionSubsystem(Robot robot, Drivetrain drivetrain) {
        this(robot, drivetrain, Mode.BIO_BUZZ);
    }

    public VisionSubsystem(Robot robot, Drivetrain drivetrain, Mode startMode) {
        HardwareMap hwMap = robot != null ? robot.hardwareMap : null;

        Position cameraPosition = new Position(DistanceUnit.INCH, 0, CAMERA_Y_OFFSET, CAMERA_HEIGHT, 0);
        YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0);

        AprilTagProcessor aprilTagTemp = null;
        try {
            aprilTagTemp = new AprilTagProcessor.Builder()
                    .setDrawTagID(true)
                    .setDrawTagOutline(true)
                    .setDrawAxes(true)
                    .setDrawCubeProjection(true)
                    .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                    .setCameraPose(cameraPosition, cameraOrientation)
                    .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .setLensIntrinsics(270.376, 270.376, 153.340, 120.421) // calibrated for 320x240
                    .build();
            aprilTagTemp.setDecimation(2.0f);
        } catch (Throwable t) {
            if (robot != null && robot.telemetry != null) {
                robot.telemetry.addData("Vision Warning", "AprilTag native library not available: " + t.getMessage());
            }
        }
        aprilTag = aprilTagTemp;

        BioBuzzFieldMappingPipeline bioBuzzPipelineTemp = null;
        OpenCvPipelineAdapter bioBuzzAdapterTemp = null;
        try {
            bioBuzzPipelineTemp = new BioBuzzFieldMappingPipeline(robot != null ? robot.telemetry : null);
            bioBuzzAdapterTemp = new OpenCvPipelineAdapter(bioBuzzPipelineTemp);
        } catch (Throwable t) {
            if (robot != null && robot.telemetry != null) {
                robot.telemetry.addData("Vision Warning", "OpenCV pipeline disabled in simulation: " + t.getMessage());
            }
        }
        bioBuzzPipeline = bioBuzzPipelineTemp;
        bioBuzzAdapter = bioBuzzAdapterTemp;

        CameraName cameraToUse = getCamera(hwMap);

        VisionPortal portal = null;
        if (cameraToUse != null && (aprilTag != null || bioBuzzAdapter != null)) {
            try {
                VisionPortal.Builder builder = new VisionPortal.Builder()
                        .setCamera(cameraToUse)
                        .setCameraResolution(new Size(320, 240));
                if (aprilTag != null) builder.addProcessor(aprilTag);
                if (bioBuzzAdapter != null) builder.addProcessor(bioBuzzAdapter);
                portal = builder.build();
            } catch (Exception e) {
                if (robot != null && robot.telemetry != null) {
                    robot.telemetry.addData("Vision Error", "Failed to build VisionPortal: " + e.getMessage());
                }
            }
        } else {
            if (robot != null && robot.telemetry != null) {
                robot.telemetry.addData("Vision Warning", "No webcam or built-in camera found in HardwareMap. Vision disabled.");
            }
        }

        this.visionPortal = portal;

        aprilTagNavigator = new AprilTagNavigator(drivetrain, aprilTag, visionPortal, robot != null ? robot.telemetry : null);

        setMode(startMode);
    }

    public void setMode(Mode mode) {
        if (mode == currentMode || visionPortal == null) return;
        boolean wantAprilTag = (mode == Mode.APRIL_TAG);
        try {
            if (aprilTag != null) visionPortal.setProcessorEnabled(aprilTag, wantAprilTag);
            if (bioBuzzAdapter != null) visionPortal.setProcessorEnabled(bioBuzzAdapter, !wantAprilTag);
            currentMode = mode;
        } catch (Exception ignored) {}
    }

    public Mode getMode() { return currentMode; }

    /** Full localization/alignment logic — getPedroPose, updateGlobalPoseEstimate, etc. */
    public AprilTagNavigator getAprilTagNavigator() { return aprilTagNavigator; }

    public BioBuzzFieldMappingPipeline.PollenTarget getBestTarget() {
        return bioBuzzPipeline != null ? bioBuzzPipeline.getPrimaryTarget() : null;
    }

    public double getFps() {
        return visionPortal != null ? visionPortal.getFps() : 0.0;
    }

    /** Closes the shared camera — call once, from Robot teardown, not from AprilTagNavigator. */
    public void close() {
        if (visionPortal != null) {
            try {
                visionPortal.close();
            } catch (Exception ignored) {}
        }
    }

    public Command periodic() {
        return infinite(() -> {
            // Background vision tasks if needed
        });
    }

    private static CameraName getCamera(HardwareMap hwMap) {
        if (hwMap == null) return null;

        // 1. Search for webcams by common default names
        String[] possibleNames = {"Webcam 1", "webcam 1", "Webcam", "webcam", "Webcam 2", "webcam 2"};
        for (String name : possibleNames) {
            try {
                WebcamName webcam = hwMap.get(WebcamName.class, name);
                if (webcam != null) return webcam;
            } catch (Exception ignored) {}
        }

        // 2. Search for any configured webcam in HardwareMap
        try {
            List<WebcamName> webcams = hwMap.getAll(WebcamName.class);
            if (webcams != null && !webcams.isEmpty()) {
                return webcams.get(0);
            }
        } catch (Exception ignored) {}

        // 3. Fallback: check if built-in camera is available on this device (e.g. phone RC)
        try {
            CameraName builtin = ClassFactory.getInstance().getCameraManager().nameFromCameraDirection(BuiltinCameraDirection.BACK);
            if (builtin != null) {
                return builtin;
            }
        } catch (Exception ignored) {}

        return null;
    }
}