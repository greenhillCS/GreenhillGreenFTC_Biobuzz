package org.firstinspires.ftc.teamcode.HelperClasses;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

public class TejPathClass {
    private Follower follower;
    private Gamepad gamepad;
    private double wallBuffer = 3; //Inches

    private boolean offAngle = true;
    private Pose leftPosOffAngle = new Pose(33, 118, Math.toRadians(133));
    private Pose rightPosOffAngle = new Pose(36, 22, Math.toRadians(237));

    private Pose leftPos = new Pose(62, 125.5, Math.toRadians(90));
    private Pose rightPos = new Pose(54.5, 13.7, Math.toRadians(-90));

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
        }else if (gamepad.dpadRightWasPressed()){
            offAngle = !offAngle;
        }else if (gamepad.rightBumperWasPressed()) {// Back Waypoint
            follower.idle();
            if(offAngle){
                follower.hold(rightPosOffAngle);
            }else{
                follower.hold(rightPos);
            }
        } else if (gamepad.leftBumperWasPressed()) {// Front Waypoint
            follower.idle();
            if(offAngle){
                follower.hold(leftPosOffAngle);
            }else{
                follower.hold(leftPos);
            }
        }
    }
}
