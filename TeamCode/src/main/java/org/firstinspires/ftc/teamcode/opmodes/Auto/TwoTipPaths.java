package org.firstinspires.ftc.teamcode.opmodes.Auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.robot.Alliance;

/**
 * Path Generator for 2-Tip High-Scoring Autonomous.
 * Uses PoseFactory mirroring for automatic Red / Blue alliance adaptation.
 */
public class TwoTipPaths {

    public final PoseFactory poseFactory;
    public final Follower follower;

    public final Pose start;
    public final Pose spike;
    public final Pose flower1;
    public final Pose flower1Control1;
    public final Pose flower1Control2;
    public final Pose flower2;
    public final Pose flower2Control1;
    public final Pose flower2Control2;
    public final Pose scan;
    public final Pose score;
    public final Pose parkControl;
    public final Pose park;

    public TwoTipPaths(Follower follower, Alliance color) {
        this.follower = follower;

        if (color == Alliance.BLUE) {
            poseFactory = PoseFactory.degrees();
        } else {
            poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);
        }

        start = poseFactory.of(88.75 + 23.622, 134.5, 0);

        spike = poseFactory.of(135, 134.5, 0);

        flower1 = poseFactory.of(95, 11.5, 270);
        flower1Control1 = poseFactory.of(112, 40, 0);
        flower1Control2 = poseFactory.of(92, 40, 0);

        flower2 = poseFactory.of(130.5, 94.33, 0);
        flower2Control1 = poseFactory.of(115, 40, 0);
        flower2Control2 = poseFactory.of(112, 96, 0);

        scan = poseFactory.of(96, 27, 90);
        score = poseFactory.of(112, 11.5, 90);

        parkControl = poseFactory.of(112, 50, 90);
        park = poseFactory.of(127, 44, 90);
    }

    public Pose start() {
        return start;
    }

    public Command spike() {
        return follow(follower, line(start, spike).linear(start, spike));
    }

    public Command spikeShoot() {
        return follow(follower, line(spike, score).linear(spike, score));
    }

    public Command flower1() {
        return follow(follower,
                Paths.curve(score, flower1Control1, flower1Control2, flower1)
                        .linear(score, flower1));
    }

    public Command flower1Shoot() {
        return follow(follower,
                line(flower1, score)
                        .heading(Interpolator.longLinear(flower1, score)));
    }

    public Command flower2() {
        return follow(follower,
                Paths.curve(score, flower2Control1, flower2Control2, flower2)
                        .linear(score, flower2));
    }

    public Command scan() {
        return follow(follower, line(flower2, scan).linear(flower2, scan));
    }

    public Command score() {
        return follow(follower, line(scan, score).linear(scan, score));
    }

    public Command scanPark() {
        return follow(follower, line(scan, park).constant(park));
    }

    public Command park() {
        return follow(follower,
                Paths.curve(score, parkControl, park).constant(park));
    }
}
