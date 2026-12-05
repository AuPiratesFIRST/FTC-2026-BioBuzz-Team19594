package org.firstinspires.ftc.teamcode.opmodes.Auto.Red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.Auto.LeftParkAuto;
import org.firstinspires.ftc.teamcode.robot.Alliance;

@Autonomous(name = "BioBuzz: Red Left Park Auto", group = "Red Auto")
public class RedLeftParkAuto extends LeftParkAuto {
    public RedLeftParkAuto() {
        super(Alliance.RED);
    }
}
