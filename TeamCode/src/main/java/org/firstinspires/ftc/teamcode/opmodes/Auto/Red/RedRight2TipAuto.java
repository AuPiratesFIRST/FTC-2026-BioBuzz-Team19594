package org.firstinspires.ftc.teamcode.opmodes.Auto.Red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.Auto.Right2TipAuto;
import org.firstinspires.ftc.teamcode.robot.Alliance;

@Autonomous(name = "BioBuzz: Red Right 2 Tip Auto", group = "Red Auto")
public class RedRight2TipAuto extends Right2TipAuto {
    public RedRight2TipAuto() {
        super(Alliance.RED);
    }
}
