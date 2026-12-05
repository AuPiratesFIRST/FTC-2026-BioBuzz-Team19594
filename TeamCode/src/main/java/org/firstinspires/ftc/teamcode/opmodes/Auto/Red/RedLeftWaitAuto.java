package org.firstinspires.ftc.teamcode.opmodes.Auto.Red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.Auto.LeftWaitAuto;
import org.firstinspires.ftc.teamcode.robot.Alliance;

@Autonomous(name = "BioBuzz: Red Left Wait Auto", group = "Red Auto")
public class RedLeftWaitAuto extends LeftWaitAuto {
    public RedLeftWaitAuto() {
        super(Alliance.RED);
    }
}
