package org.firstinspires.ftc.teamcode.opmodes.Auto.Blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.Auto.LeftWaitAuto;
import org.firstinspires.ftc.teamcode.robot.Alliance;

@Autonomous(name = "BioBuzz: Blue Left Wait Auto", group = "Blue Auto")
public class BlueLeftWaitAuto extends LeftWaitAuto {
    public BlueLeftWaitAuto() {
        super(Alliance.BLUE);
    }
}
