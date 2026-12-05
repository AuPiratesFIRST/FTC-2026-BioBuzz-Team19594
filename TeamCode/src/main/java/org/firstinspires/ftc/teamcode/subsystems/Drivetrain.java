package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.LockController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;

@Config
public class Drivetrain {

    public static double snapAngle = 15;
    public static double minTranslationalPower = 0.1;
    public static double joystickDeadZone = 0.05;
    public static double translationExponent = 1.5;
    public static double minTurnPower = 0.1;
    public static double turnExponent = 3.0;
    public static double relativeDriveOffsetRadians = Math.PI / 2;

    // Shared static pose to hand off location from Auto to TeleOp
    private static Pose poseTransfer = Pose.zero();

    public final Follower follower;
    private final Telemetry telemetry;
    private final DcMotorEx leftFront, rightFront, leftRear, rightRear;

    // Active position and heading brake controllers
    public final LockController headingLock = new LockController(0.5, 0.05, 0.05, 0.05, 0.5, true);
    public final LockController xLock = new LockController(0.2, 0.05, 0.05, 0.05, 0.5, false);
    public final LockController yLock = new LockController(0.2, 0.05, 0.05, 0.05, 0.5, false);

    public Drivetrain(Robot robot) {
        this(robot != null ? robot.hardwareMap : null, robot != null ? robot.telemetry : null);
    }

    public Drivetrain(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.follower = Constants.create(hardwareMap);

        headingLock.enabled = false;
        xLock.enabled = false;
        yLock.enabled = false;

        if (poseTransfer != null && !poseTransfer.equals(Pose.zero())) {
            follower.setPose(poseTransfer);
        }

        DcMotorEx lf = null, rf = null, lr = null, rr = null;
        if (hardwareMap != null) {
            try {
                lf = hardwareMap.get(DcMotorEx.class, "frontLeft");
                rf = hardwareMap.get(DcMotorEx.class, "frontRight");
                lr = hardwareMap.get(DcMotorEx.class, "backLeft");
                rr = hardwareMap.get(DcMotorEx.class, "backRight");
            } catch (Exception ignored) {}
        }

        leftFront = lf;
        rightFront = rf;
        leftRear = lr;
        rightRear = rr;

        if (leftFront != null) leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (rightFront != null) rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (leftRear != null) leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (rightRear != null) rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public static void localize(Pose pose) {
        poseTransfer = pose;
    }

    public static void setTransferPose(Pose pose) {
        poseTransfer = pose;
    }

    public void usePreviousStartingPose() {
        if (poseTransfer != null) {
            follower.setPose(poseTransfer);
        }
    }

    /**
     * Advanced field-centric driver control with exponential joystick curves,
     * cardinal axis snapping, and active heading/position locking.
     */
    public void drive(double y, double x, double turn) {
        turn = scaleInput(turn, minTurnPower, joystickDeadZone, turnExponent);

        double relativeHeading = follower.pose().heading() + relativeDriveOffsetRadians;

        Vector2D fieldInput = scaleTranslationInput(Vector2D.cartesian(x, y));
        Vector2D unsnappedInput = fieldInput.rotate(-relativeHeading);
        Vector2D snappedInput = snapToAxis(unsnappedInput);
        Vector2D fieldTranslation = snappedInput.rotate(relativeHeading);

        double outX = xLock.getOutput(fieldTranslation.x(), follower.pose().x(), follower.velocity().vx);
        double outY = yLock.getOutput(fieldTranslation.y(), follower.pose().y(), follower.velocity().vy);
        double outTurn = headingLock.getOutput(turn, follower.pose().heading(), follower.velocity().omega);

        Vector2D robotTranslational = Vector2D.cartesian(outX, outY).rotate(-relativeHeading);

        follower.manual(
                robotTranslational.x(),
                robotTranslational.y(),
                outTurn
        );
    }

    public void arcadeDrive(double forward, double strafe, double turn, boolean robotCentric) {
        if (robotCentric) {
            ManualDrive.driveOrHold(follower, forward, strafe, turn);
        } else {
            DrivePowers powers = ManualDrive.fieldCentric(forward, strafe, turn, follower.pose().heading());
            ManualDrive.driveOrHold(follower, powers);
        }
    }

    private static double scaleInput(double input, double minPower, double deadZone, double exponent) {
        if (Math.abs(input) <= deadZone) {
            return 0;
        }

        double normalizedInput = (Math.abs(input) - deadZone) / (1 - deadZone);

        return Math.signum(input) * (
                minPower + (1 - minPower) * Math.pow(normalizedInput, exponent)
        );
    }

    private Vector2D scaleTranslationInput(Vector2D input) {
        double magnitude = input.magnitude();

        if (magnitude <= joystickDeadZone) {
            return Vector2D.cartesian(0, 0);
        }

        double scaledMagnitude = scaleInput(
                Math.min(magnitude, 1),
                minTranslationalPower,
                joystickDeadZone,
                translationExponent
        );

        return Vector2D.polar(
                scaledMagnitude,
                input.theta()
        );
    }

    private Vector2D snapToAxis(Vector2D vector) {
        double angle = vector.theta();
        double nearestAxis = Math.rint(angle / (Math.PI / 2)) * (Math.PI / 2);

        if (Math.abs(angle - nearestAxis) < Math.toRadians(snapAngle)) {
            return Vector2D.polar(vector.magnitude(), nearestAxis);
        }

        return vector;
    }

    public Pose getPose() {
        return follower.pose();
    }

    public Pose pose() {
        return follower.pose();
    }

    public double getHeading() {
        return follower != null && follower.pose() != null ? follower.pose().heading() : 0.0;
    }

    public double getHeadingDegrees() {
        return Math.toDegrees(getHeading());
    }

    public Velocity velocity() {
        return follower.velocity();
    }

    public Follower getFollower() {
        return follower;
    }

    public Command followPath(Path path) {
        return com.pedropathing.ivy.pedro.PedroCommands.follow(follower, path);
    }

    public Command follow(Path path) {
        return com.pedropathing.ivy.pedro.PedroCommands.follow(follower, path);
    }

    public Command periodic() {
        return infinite(() -> {
            follower.update();
            poseTransfer = follower.pose();

            // Update goal target selection and shoot-on-the-move velocity lead compensation
            org.firstinspires.ftc.teamcode.Constants.HivePoses.update(follower);
            org.firstinspires.ftc.teamcode.util.VelocityCompensationCalculator.update(follower);

            if (telemetry != null) {
                telemetry.addData("X", follower.pose().x());
                telemetry.addData("Y", follower.pose().y());
                telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
                telemetry.addData("RobotPose", String.format("%.2f,%.2f,%.2f", follower.pose().x(), follower.pose().y(), follower.pose().heading()));
            }
        });
    }
}
