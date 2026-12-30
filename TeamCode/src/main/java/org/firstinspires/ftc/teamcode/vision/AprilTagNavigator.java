package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.Comparator;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Streamlined AprilTag Navigator for BIOBUZZ.
 * Focuses on Target UP/DOWN State Detection, Vertical Motion Tracking, Alignment Corrections,
 * and Camera Settings Control.
 */
public class AprilTagNavigator {

    private final Drivetrain drivetrain;
    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;
    private final Telemetry telemetry;

    private static final double CAMERA_HEIGHT = 9.375;
    private static final double MAX_DETECTION_DISTANCE = 250.0;

    private int cameraExposureMs = 14;
    private int cameraGain = 35;
    private boolean cameraControlsSet = false;

    private double lastErrorX = 0;
    private double lastTime = 0;
    private final ElapsedTime alignmentTimer = new ElapsedTime();

    private double lastZ = 0;
    private double lastZTime = 0;
    private double currentVz = 0; // in/s

    public enum HiveState {
        RED_TILTED_UP(+30.0),
        BLUE_TILTED_UP(-30.0);

        public final double pitchAngleDegrees;
        HiveState(double pitchAngleDegrees) {
            this.pitchAngleDegrees = pitchAngleDegrees;
        }
    }

    public enum VerticalDirection {
        STATIONARY,
        MOVING_UP,
        MOVING_DOWN
    }

    private HiveState currentHiveState = HiveState.RED_TILTED_UP;

    public AprilTagNavigator(Drivetrain drivetrain, AprilTagProcessor aprilTag,
                             VisionPortal visionPortal, Telemetry telemetry) {
        this.drivetrain = drivetrain;
        this.aprilTag = aprilTag;
        this.visionPortal = visionPortal;
        this.telemetry = telemetry;
    }

    public void setHiveState(HiveState state) {
        this.currentHiveState = state;
    }

    public HiveState getHiveState() {
        return currentHiveState;
    }

    /**
     * Calculates the current physical Z-height (in inches) of the detected target AprilTag.
     */
    public double getDetectedZHeight() {
        AprilTagDetection detection = getBestDetection();
        if (detection == null || detection.ftcPose == null) {
            return 0.0;
        }
        double elevationRad = Math.toRadians(-detection.ftcPose.pitch);
        return CAMERA_HEIGHT + (detection.ftcPose.range * Math.sin(elevationRad));
    }

    /**
     * Returns true if the target is in the UP state (> 42 inches Z-height).
     */
    public boolean isTargetUp() {
        double z = getDetectedZHeight();
        return z > 42.05;
    }

    /**
     * Returns true if the target is in the DOWN state (<= 42 inches Z-height).
     */
    public boolean isTargetDown() {
        double z = getDetectedZHeight();
        return z > 0 && z <= 42.05;
    }

    /**
     * Calculates the vertical velocity (dz/dt in inches/sec) of the target.
     */
    public double getVerticalVelocityInchesPerSecond() {
        double currentZ = getDetectedZHeight();
        double now = alignmentTimer.seconds();
        if (lastZTime > 0 && (now - lastZTime) > 0.01 && currentZ > 0) {
            double dt = now - lastZTime;
            double rawVz = (currentZ - lastZ) / dt;
            currentVz = currentVz * 0.7 + rawVz * 0.3; // Low pass filter
        }
        lastZ = currentZ;
        lastZTime = now;
        return currentVz;
    }

    /**
     * Returns whether the target is STATIONARY, MOVING_UP, or MOVING_DOWN.
     */
    public VerticalDirection getVerticalDirection() {
        double vz = getVerticalVelocityInchesPerSecond();
        if (vz > 2.0) return VerticalDirection.MOVING_UP;
        if (vz < -2.0) return VerticalDirection.MOVING_DOWN;
        return VerticalDirection.STATIONARY;
    }

    /**
     * Dynamic detection: calculates tag Z-height to determine if the target side
     * is Tilted Up or Tilted Down.
     */
    public HiveState detectHiveState() {
        AprilTagDetection detection = getBestDetection();
        if (detection == null || detection.ftcPose == null) {
            return currentHiveState;
        }

        double detectedZ = getDetectedZHeight();

        if (detectedZ > 42.05) {
            currentHiveState = HiveState.RED_TILTED_UP;
        } else {
            currentHiveState = HiveState.BLUE_TILTED_UP;
        }

        return currentHiveState;
    }

    public int getTagId(AprilTagDetection detection) {
        if (detection instanceof AprilTagSingleDetection) {
            return ((AprilTagSingleDetection) detection).id;
        }
        return -1;
    }

    public boolean isHiveTag(AprilTagDetection detection) {
        if (detection == null) return false;

        if (detection instanceof AprilTagClusterDetection) {
            return true;
        } else if (detection instanceof AprilTagSingleDetection) {
            int id = ((AprilTagSingleDetection) detection).id;
            return (id >= 30 && id <= 45) || (id >= 4 && id <= 7);
        }
        return false;
    }

    public AprilTagDetection getBestDetectionForTag(int tagId) {
        if (aprilTag == null || aprilTag.getDetections() == null) return null;
        return aprilTag.getDetections().stream()
                .filter(tag -> tag.ftcPose != null && tag.ftcPose.range <= MAX_DETECTION_DISTANCE)
                .filter(tag -> (tagId == -1) ? isHiveTag(tag) : (getTagId(tag) == tagId))
                .min(Comparator.comparingDouble(tag -> tag.ftcPose.range))
                .orElse(null);
    }

    public AprilTagDetection getBestDetection() {
        return getBestDetectionForTag(-1);
    }

    public void initializeCameraControls() {
        if (!cameraControlsSet && visionPortal != null) {
            if (setCameraControls(cameraExposureMs, cameraGain)) {
                cameraControlsSet = true;
            }
        }
    }

    public boolean setCameraControls(int exposureMs, int gain) {
        if (visionPortal == null || visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) return false;
        try {
            ExposureControl exp = visionPortal.getCameraControl(ExposureControl.class);
            if (exp.getMode() != ExposureControl.Mode.Manual) {
                exp.setMode(ExposureControl.Mode.Manual);
                Thread.sleep(50);
            }
            exp.setExposure(exposureMs, TimeUnit.MILLISECONDS);
            GainControl g = visionPortal.getCameraControl(GainControl.class);
            g.setGain(Range.clip(gain, g.getMinGain(), g.getMaxGain()));
            return true;
        } catch (Exception e) { return false; }
    }

    public List<AprilTagDetection> getRawDetections() { return aprilTag.getDetections(); }

    public void closeVision() { if (visionPortal != null) visionPortal.close(); }

    public double[] calculateAlignmentCorrections(AprilTagDetection tag, double desiredDist,
                                                  Double targetHeadingRad, double currentHeadingRad,
                                                  double dbX, double dbY, double dbAngleDeg,
                                                  double kPS, double kPF, double kPR, double kDS, double maxP) {
        if (tag == null || tag.ftcPose == null) {
            lastErrorX = 0;
            lastTime = 0;
            return new double[]{0, 0, 0, 0.0};
        }

        double currentTime = alignmentTimer.seconds();
        double deltaTime = (lastTime == 0) ? 0.02 : (currentTime - lastTime);

        double fErr = tag.ftcPose.y - desiredDist;
        double fP = (Math.abs(fErr) > dbY) ? fErr * kPF : 0;

        double errorX = tag.ftcPose.x;
        double dTermX = (deltaTime > 0) ? ((errorX - lastErrorX) / deltaTime) * kDS : 0;
        double sP = (Math.abs(errorX) > dbX) ? (errorX * kPS + dTermX) : 0;

        double tP;
        double angleErrDeg;

        if (targetHeadingRad != null) {
            double headingErrRad = AngleUnit.normalizeRadians(targetHeadingRad - currentHeadingRad);
            angleErrDeg = Math.toDegrees(headingErrRad);
            tP = headingErrRad * kPR * 57.29;
        } else {
            angleErrDeg = tag.ftcPose.bearing;
            tP = (Math.abs(angleErrDeg) > dbAngleDeg) ? angleErrDeg * kPR : 0;
        }

        lastErrorX = errorX;
        lastTime = currentTime;

        boolean aligned = Math.abs(fErr) <= dbY
                && Math.abs(errorX) <= dbX
                && Math.abs(angleErrDeg) <= dbAngleDeg;

        return new double[]{
                Range.clip(sP, -maxP, maxP),
                Range.clip(fP, -maxP, maxP),
                Range.clip(tP, -maxP, maxP),
                aligned ? 1.0 : 0.0
        };
    }

    public double[] calculateAlignmentCorrections(AprilTagDetection tag, double desiredDist, double desiredAngle,
                                                  double dbX, double dbY, double dbAngle,
                                                  double kPS, double kPF, double kPR, double maxP) {
        return calculateAlignmentCorrections(tag, desiredDist, null, 0, dbX, dbY, dbAngle, kPS, kPF, kPR, 0.03, maxP);
    }
}
