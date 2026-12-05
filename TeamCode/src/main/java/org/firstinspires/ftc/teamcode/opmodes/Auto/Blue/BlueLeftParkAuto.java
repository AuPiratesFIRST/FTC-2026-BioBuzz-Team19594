package org.firstinspires.ftc.teamcode.opmodes.Auto.Blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.Auto.LeftParkAuto;
import org.firstinspires.ftc.teamcode.robot.Alliance;

@Autonomous(name = "BioBuzz: Blue Left Park Auto", group = "Blue Auto")
public class BlueLeftParkAuto extends LeftParkAuto {
    public BlueLeftParkAuto() {
        super(Alliance.BLUE);
    }
}
