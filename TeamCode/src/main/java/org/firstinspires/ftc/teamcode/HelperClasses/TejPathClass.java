package org.firstinspires.ftc.teamcode.HelperClasses;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Position_Storage;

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

    //Orbit variables
    public enum OrbitStates {
        LEFT,
        RIGHT,
        OFF,
        ON
    }
    public OrbitStates orbitState = OrbitStates.OFF;
    public OrbitStates side = OrbitStates.RIGHT;
    private double shooterRelativeLateralOffset = 3; // Inches
    private int shooterRelativeSign = -1; // -1 for left side, 1 for right side
    private double maxAngularVelocity = Math.toRadians(0.1); // Degrees then to radians for calculations later
    private double distance = 42; // Inches
    private Pose leftGoal = new Pose(57.8, 83.5);
    private Pose rightGoal = new Pose(57.8, 56.5);

    public TejPathClass(Follower follower, Gamepad gamepad, Telemetry telemetry){
        this.follower = follower;
        this.gamepad = gamepad;
        this.telemetry = telemetry;
    }

    public void update() {

        if (gamepad.dpadLeftWasPressed()) {
            follower.idle();
            switch(Position_Storage.storeColor) {
                case RED:
                follower.setPose(resetPos);
                follower.hold(resetPos);
                break;

                case BLUE:
                    Pose bluePos = new Pose(141-resetPos.x(), 141-resetPos.y(), resetPos.heading() + Math.toRadians(180));
                    follower.setPose(bluePos);
                    follower.hold(bluePos);
                    break;
            }
        } else if (gamepad.dpadRightWasPressed()) {
            offAngle = !offAngle;
        } else if (gamepad.rightBumperWasPressed()) {// Back Waypoint
            follower.idle();
            switch (Position_Storage.storeColor) {
                case RED:
                    if (offAngle) {
                        follower.hold(rightPosOffAngle);
                    } else {
                        follower.hold(rightPos);
                    }
                    break;
                case BLUE:
                    if (offAngle) {
                        Pose bluePos = new Pose(141 - rightPosOffAngle.x(), 141 - rightPosOffAngle.y(), rightPosOffAngle.heading() + Math.toRadians(180));
                        follower.hold(bluePos);
                    } else {
                        Pose bluePos = new Pose(141 - rightPos.x(), 141 - rightPos.y(), rightPos.heading() + Math.toRadians(180));
                        follower.hold(bluePos);
                    }
                    break;
            }
        } else if (gamepad.leftBumperWasPressed()) {// Front Waypoint
            follower.idle();
            switch(Position_Storage.storeColor) {
                case RED:

                    if (offAngle) {

                        follower.hold(leftPosOffAngle);
                    } else {
                        follower.hold(leftPos);
                    }
                    break;

                case BLUE:
                    if (offAngle) {
                        Pose bluePos = new Pose(141 - leftPosOffAngle.x(), 141 - leftPosOffAngle.y(), leftPosOffAngle.heading() + Math.toRadians(180));
                        follower.hold(bluePos);
                    } else {
                        Pose bluePos = new Pose(141 - leftPos.x(), 141 - leftPos.y(), leftPos.heading() + Math.toRadians(180));
                        follower.hold(bluePos);
                    }
                    break;
            }
        }


        if(offAngle) {
            telemetry.addData("Waypoint mode: ", "Off Angle");
        }else{
            telemetry.addData("Waypoint mode: ", "Normal");
        }
    }
    public void updateOrbit(){
        if(gamepad.rightBumperWasPressed()){
            side = OrbitStates.RIGHT;
            orbitState = OrbitStates.ON;
        }else if(gamepad.leftBumperWasPressed()){
            side = OrbitStates.LEFT;
            orbitState = OrbitStates.ON;
        }
        switch(orbitState) {

            case ON:

                if(Math.abs(gamepad.left_stick_y) + Math.abs(gamepad.left_stick_x) >= 0.001){
                    orbitState = OrbitStates.OFF;
                }

                Pose currentGoal = new Pose(0, 0);

                switch(side){
                    case LEFT:
                        currentGoal = leftGoal;
                        break;
                    case RIGHT:
                        currentGoal = rightGoal;
                }

                double shooterX = shooterRelativeSign * shooterRelativeLateralOffset * Math.sin(Math.toRadians(follower.pose().heading()));
                double shooterY = - shooterRelativeSign * shooterRelativeLateralOffset * Math.cos(Math.toRadians(follower.pose().heading()));

                double currentAngle = Math.toRadians(90) - Math.atan2(currentGoal.y() - (follower.pose().y() + shooterY), currentGoal.x() - (follower.pose().x() + shooterX));
                double newAngle = currentAngle + (maxAngularVelocity * gamepad.right_stick_x);

                double heading = Math.toRadians(90) - newAngle + Math.toRadians(180); //Add 180 because the robot needs to face backwards to shoot
                shooterX = -shooterRelativeLateralOffset * Math.cos(heading + (Math.PI / 2));
                shooterY = -shooterRelativeLateralOffset * Math.sin(heading + (Math.PI / 2));

                Pose newPose = new Pose(currentGoal.x() - (distance * Math.sin(Math.toRadians(newAngle)) + shooterX), currentGoal.y() - (distance * Math.cos(Math.toRadians(newAngle)) + shooterY), heading);
                follower.hold(newPose);
                break;

            case OFF:
                break;
        }
        telemetry.addLine("---Orbit---");
        telemetry.addData("Orbit State", orbitState);
        telemetry.addData("Orbit Side", orbitState);
    }
}
