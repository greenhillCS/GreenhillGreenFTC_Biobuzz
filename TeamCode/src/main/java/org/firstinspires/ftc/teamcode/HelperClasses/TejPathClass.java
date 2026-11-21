package org.firstinspires.ftc.teamcode.HelperClasses;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

public class TejPathClass {
    private Follower follower;
    private Gamepad gamepad;
    private double wallBuffer = 3; //Inches
    private Pose leftPos = new Pose(62, 126, Math.toRadians(90));
    private Pose rightPos = new Pose(54, 13.7, Math.toRadians(-90));
    private Pose resetPos = new Pose(8.4, 9.7, Math.toRadians(-90));

    public TejPathClass(Follower follower, Gamepad gamepad){
        this.follower = follower;
        this.gamepad = gamepad;
    }

    public void update(){
        if (gamepad.dpadLeftWasPressed()) {
            follower.idle();
            follower.setPose(resetPos);
            follower.hold(resetPos);
        } else if (gamepad.rightBumperWasPressed()) {// Back Waypoint
            follower.idle();
            follower.hold(rightPos);
        } else if (gamepad.leftBumperWasPressed()) {// Front Waypoint
            follower.idle();
            follower.hold(leftPos);
        }
    }
}
