package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * Storage class to preserve robot pose and state (starting pose, ending pose, alliance color)
 * across OpMode transitions (from Autonomous to TeleOp).
 */
public class OpModeStorage {
    public static Pose autonomousStartPose = new Pose(0, 0, 0);
    public static Pose autonomousEndPose = new Pose(0, 0, 0);
}
