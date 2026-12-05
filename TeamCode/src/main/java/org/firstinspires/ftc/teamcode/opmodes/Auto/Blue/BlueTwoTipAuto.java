package org.firstinspires.ftc.teamcode.opmodes.Auto.Blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.Auto.TwoTipAuto;
import org.firstinspires.ftc.teamcode.robot.Alliance;

@Autonomous(name = "BioBuzz: Blue Two Tip Auto", group = "Blue Auto")
public class BlueTwoTipAuto extends TwoTipAuto {
    public BlueTwoTipAuto() {
        super(Alliance.BLUE);
    }
}
