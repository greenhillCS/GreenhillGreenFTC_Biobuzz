package org.firstinspires.ftc.teamcode.HelperClasses;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
           0
           |
(-) angle  | (+) angle
           |
-90------Turret-----90
           |
           |
           |
 */

public class TurretMotorClass {
    enum TARGET {
        FAR,
        NEAR
    }
    TARGET currentTarget = TARGET.NEAR;

    enum MODE {
        MOVING,
        LOCKED,
        OUT_OF_BOUNDS
    }
    public MODE mode = MODE.MOVING;

    private HardwareMap hardwareMap;
    private Gamepad gamepad;
    private Telemetry telemetry;
    private Follower follower;

    private DcMotorEx turretMotor;
    private DigitalChannel magnetSensor;

    private double localizeVelo = 500; // TPS
    private double maxVelo = 1500; // TPS

    private double maxRightBound = 90; // Degrees
    private double maxLeftBound = -90; // Degrees
    private double ticksPerRevolution = 100; // Encoder Ticks, update this based on the motor being used with the gear ratio in mind

    private Pose farTargetPos = new Pose(57.5, 87.5);
    private Pose nearTargetPos = new Pose(57.5, 52.5);

    private Pose turretOffset = new Pose(0, 0, 0);

    public TurretMotorClass(HardwareMap h, Gamepad g, Telemetry t, Follower f){
        hardwareMap = h;
        gamepad = g;
        telemetry = t;
        follower = f;

        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(10, 0, 0.01, 12));
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        magnetSensor = hardwareMap.get(DigitalChannel.class, "turret_magnet");
        magnetSensor.setMode(DigitalChannel.Mode.INPUT);
    }
    public TurretMotorClass(HardwareMap h, Gamepad g, Telemetry t, Follower f, Pose offset){
        this(h, g, t, f);
        turretOffset = offset;
    }

    public void localize(){
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretMotor.setVelocity(localizeVelo);

        while(getAngle() < maxRightBound){
            if(!magnetSensor.getState()){
                turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            }
        }
        moveTo(0);
    }
    public void updateTarget(Pose currentPos){
        if(currentPos.y() > 80){
            currentTarget = TARGET.FAR;
        }else if(currentPos.y() < 60) {
            currentTarget = TARGET.NEAR;
        }
    }
    public double angleToTarget(Pose currentPos){

        Pose targetPos = new Pose(71, 71);

        switch(currentTarget){
            case FAR:
                targetPos = farTargetPos;
                break;
            case NEAR:
                targetPos = nearTargetPos;
                break;
        }
        double currentHeading = currentPos.heading();
        Pose turretAngledOffset = new Pose(((turretOffset.y() * Math.sin(Math.toRadians(currentHeading))) + (turretOffset.x() * Math.cos(Math.toRadians(currentHeading)))),
                (-(turretOffset.y() * Math.cos(Math.toRadians(currentHeading))) - (turretOffset.x() * Math.sin(Math.toRadians(currentHeading)))));

        return (currentHeading - Math.toDegrees(Math.atan2(targetPos.y() - (currentPos.y() - turretAngledOffset.y()), targetPos.x() - (currentPos.x() - turretAngledOffset.x())))) % 360;
    }
    public double getAngle(){
        return turretMotor.getCurrentPosition() * (ticksPerRevolution / 360);
    }
    public double getAngle(double pos){
        return pos * (ticksPerRevolution / 360);
    }
    public void moveTo(double angle){
        turretMotor.setTargetPosition((int) (angle * (ticksPerRevolution / 360)));
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    }
    public void update(){
        Pose currentPos = follower.pose();

        updateTarget(currentPos);

        double angle = angleToTarget(currentPos);
        moveTo(Math.max(maxLeftBound, Math.min(maxRightBound, angle)));


        if(turretMotor.isBusy()){
            turretMotor.setVelocity(maxVelo);
            mode = MODE.MOVING;
        }
        else{
            turretMotor.setVelocity(0);
            mode = MODE.LOCKED;
        }

        if(angle <= maxLeftBound || angle >= maxRightBound){
            mode = MODE.OUT_OF_BOUNDS;
        }

        telemetry.addLine("---Turret---");
        telemetry.addData("Target Turret Angle", angle);
        telemetry.addData("Current Turret Angle", getAngle());
        telemetry.addData("Current Target Goal", currentTarget);
        telemetry.addData("Mode", mode);
    }
}
