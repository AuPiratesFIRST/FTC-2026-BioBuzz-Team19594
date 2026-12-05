package org.firstinspires.ftc.teamcode.opmodes.Auto.Blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.Auto.WrenchDressingAuto;
import org.firstinspires.ftc.teamcode.robot.Alliance;

@Autonomous(name = "BioBuzz: Blue Wrench Dressing Auto", group = "Blue Auto")
public class BlueWrenchDressingAuto extends WrenchDressingAuto {
    public BlueWrenchDressingAuto() {
        super(Alliance.BLUE);
    }
}
