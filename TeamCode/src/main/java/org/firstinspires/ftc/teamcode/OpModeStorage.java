package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * Storage class to preserve robot state (e.g. autonomous end pose, alliance color)
 * across OpMode transitions (from Autonomous to TeleOp).
 */
public class OpModeStorage {
    public static Pose autonomousEndPose = new Pose(0, 0, 0);
}
