package org.firstinspires.ftc.teamcode.HelperClasses;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class TejPathClass {
    private Follower follower;
    private Gamepad gamepad;
    private Telemetry telemetry;
    private double wallBuffer = 3; //Inches

    private boolean offAngle = true;
    private Pose leftPosOffAngle = new Pose(36.5, 117.5, Math.toRadians(133));
    private Pose rightPosOffAngle = new Pose(35.5, 22, Math.toRadians(237));

    private Pose leftPos = new Pose(66, 124, Math.toRadians(90));
    private Pose rightPos = new Pose(54.5, 14, Math.toRadians(-90));

    private Pose resetPos = new Pose(8.4, 9.7, Math.toRadians(-90));

    public TejPathClass(Follower follower, Gamepad gamepad, Telemetry telemetry){
        this.follower = follower;
        this.gamepad = gamepad;
        this.telemetry = telemetry;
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
        if(offAngle) {
            telemetry.addData("Waypoint mode: ", "Off Angle");
        }else{
            telemetry.addData("Waypoint mode: ", "Normal");
        }
    }
}
