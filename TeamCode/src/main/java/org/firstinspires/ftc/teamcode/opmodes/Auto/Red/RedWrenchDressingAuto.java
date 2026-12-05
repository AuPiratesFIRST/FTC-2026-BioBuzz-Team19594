package org.firstinspires.ftc.teamcode.opmodes.Auto.Red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.Auto.WrenchDressingAuto;
import org.firstinspires.ftc.teamcode.robot.Alliance;

@Autonomous(name = "BioBuzz: Red Wrench Dressing Auto", group = "Red Auto")
public class RedWrenchDressingAuto extends WrenchDressingAuto {
    public RedWrenchDressingAuto() {
        super(Alliance.RED);
    }
}
