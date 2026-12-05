package org.firstinspires.ftc.teamcode.opmodes.Auto.Red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.Auto.TwoTipAuto;
import org.firstinspires.ftc.teamcode.robot.Alliance;

@Autonomous(name = "BioBuzz: Red Two Tip Auto", group = "Red Auto")
public class RedTwoTipAuto extends TwoTipAuto {
    public RedTwoTipAuto() {
        super(Alliance.RED);
    }
}
