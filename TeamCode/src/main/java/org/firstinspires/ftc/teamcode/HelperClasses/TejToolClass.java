package org.firstinspires.ftc.teamcode.HelperClasses;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class TejToolClass {
    private int shooterVelocityTeleOp = 1840;
    private int shooterVelocityAuton = 1880;
    private double voltageCutoff = 12;
    private double intakePower = 1;
    private double gatePos = 1;
    private HardwareMap hardwareMap;
    private Gamepad gamepad;
    private Telemetry telemetry;
    private PIDF pidf;
    private PIDF pidfTest;
    private DcMotor intake;
    private DcMotorEx shooter;
    private Servo gate;
    private Servo flowerServo;

    //Update 1 Variables
    private boolean intakeReverse = false;
    private boolean shooterActive = true;

    //Update 2 Variables
    private double PreShootInterval = 300;
    private double PostShootInterval = 150;
    private enum RobotState {
        INTAKE,
        SHOOT,
        REVERSE,
        OFF
    }

    //Flower Update Variables
    private enum FlowerState {
        UP,
        DOWN
    }
    private FlowerState flowerState = FlowerState.DOWN;
    private boolean flowerUp = true;
    private double flowerDownPos = 0.0;
    private double oscillationPos = 0.1;
    private double oscillationTime = 0.4;
    private ElapsedTime flowerTime = new ElapsedTime();

    // Simplified into two clean alternating loop states
    private enum ServoState {
        GATE_CLOSED,
        GATE_OPEN
    }
    private ServoState currentServoState = ServoState.GATE_CLOSED;
    private RobotState currentRobotState = RobotState.INTAKE;


    private ElapsedTime timer = new ElapsedTime();
    public TejToolClass (HardwareMap hardwareMap, Gamepad gamepad, Telemetry telemetry){
        this.hardwareMap = hardwareMap;
        this.gamepad = gamepad;
        this.telemetry = telemetry;

        pidf = new PIDF(200, 0, 0.01, 12.33);//140, 0, 0.01, 11.8

        pidfTest = new PIDF(200, 0, 0.01, 12.33);

        intake = hardwareMap.get(DcMotor.class, "intake"); // Port 0
        shooter = hardwareMap.get(DcMotorEx.class,"shooter"); // Port 1
//        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        double[] pids = pidf.getPID();
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pids[0], pids[1], pids[2], pids[3]));

        gate = hardwareMap.get(Servo.class, "gate"); // Port 5 (Expansion hub)
        gateClose();
        flowerServo = hardwareMap.get(Servo.class, "flower");
        flowerUp();

        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    //Shooter Stuff---------------------------------------------------------------------------------
    public void shooterOn(){
        shooter.setVelocity(shooterVelocityTeleOp);
    }
    public void shooterOn(boolean isAuton){
        if (isAuton){
            shooter.setVelocity(shooterVelocityAuton);
        }else {
            shooter.setVelocity(shooterVelocityTeleOp);
        }
    }
    public void shooterOn(int velo){
        shooter.setVelocity(velo);
    }
    public void shooterOff(){
        shooter.setVelocity(0);
    }
    public double getVelo(){
        return shooter.getVelocity();
    }
    public void updateVelo(){
        if (gamepad.leftBumperWasPressed()) {
            shooterVelocityTeleOp -= 10;
        }

        if (gamepad.rightBumperWasPressed()) {
            shooterVelocityTeleOp += 10;
        }
    }
    public void updateShooter(){

        double currentVoltage = hardwareMap.voltageSensor.iterator().next().getVoltage();

        double[] pids = pidf.getPID();
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pids[0], pids[1], pids[2], pids[3] * Math.max(1, voltageCutoff / currentVoltage)));

        if (gamepad.yWasPressed()){
            shooterActive = !shooterActive;
        }

        if(shooterActive) {
            shooterOn();
        } else {
            shooterOff();
        }

        telemetry.addData("Shooter Velocity Target", shooterVelocityTeleOp);
    }
    public void updateShooterAuton(){
        double currentVoltage = hardwareMap.voltageSensor.iterator().next().getVoltage();

        double[] pids = pidf.getPID();
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pids[0], pids[1], pids[2], pids[3] * Math.max(1, voltageCutoff / currentVoltage)));
    }
    public void updateShooterPIDF(){
        double currentVelo = shooter.getVelocity();
        double currentVoltage = hardwareMap.voltageSensor.iterator().next().getVoltage();

        double[] pids = pidf.getPID();
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pids[0], pids[1], pids[2], pids[3] * Math.max(1, voltageCutoff / currentVoltage)));

        shooter.setVelocity(shooterVelocityTeleOp);

        telemetry.addData("Shooter Velocity Target", shooterVelocityTeleOp);
        telemetry.addData("Shooter Velocity Current", currentVelo);
    }
    public void updateShooterPIDF(PIDF pidf){
        double currentVelo = shooter.getVelocity();
        double currentVoltage = hardwareMap.voltageSensor.iterator().next().getVoltage();

        double[] pids = pidf.getPID();
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pids[0], pids[1], pids[2], pids[3] * Math.max(1, voltageCutoff / currentVoltage)));

        shooter.setVelocity(shooterVelocityTeleOp);

        telemetry.addData("Shooter Velocity Target", shooterVelocityTeleOp);
        telemetry.addData("Shooter Velocity Current", currentVelo);
    }

    //Gate Stuff------------------------------------------------------------------------------------
    public void gateOpen(){
        gate.setPosition(gatePos);
    }
    public void gateClose(){
        gate.setPosition(0);
    }
    public void updateGate(){
        if(gamepad.b) {
            gateOpen();
        }else{
            gateClose();
        }
    }

    //Intake Stuff----------------------------------------------------------------------------------
    public void intakeOn(){
        intake.setPower(intakePower);
    }
    public void intakeOn(boolean reverse){
        if (reverse) {
            intake.setPower(-intakePower);
        }else {
            intake.setPower(intakePower);
        }
    }
    public void intakeOff(){
        intake.setPower(0);
    }
    public void updateIntake(){
        if (gamepad.left_trigger_pressed){
            intakeReverse = true;
        }else{
            intakeReverse = false;
        }

        if(gamepad.right_trigger_pressed){
            intakeOn(intakeReverse);
        }else{
            intakeOff();
        }
    }

    //Flower Stuff----------------------------------------------------------------------------------
    public void flowerUp(){
        flowerServo.setPosition(1);
    }
    public void flowerDown(){
        flowerServo.setPosition(flowerDownPos);
    }
    public void flowerDown(boolean up){
        if (up) {
            flowerServo.setPosition(flowerDownPos + oscillationPos);
        }else {
            flowerServo.setPosition(flowerDownPos);
        }
    }
    public void updateFlower(){
        if(gamepad.xWasPressed()){
            flowerUp = !flowerUp;
        }
        if(flowerUp){
            flowerUp();
        }else{
            switch (flowerState) {
                case UP:

                    if(flowerTime.seconds() > oscillationTime){
                        flowerState = FlowerState.DOWN;
                        flowerTime.reset();
                    }

                    flowerDown(true);

                    break;
                case DOWN:

                    if(flowerTime.seconds() > oscillationTime){
                        flowerState = FlowerState.UP;
                        flowerTime.reset();
                    }

                    flowerDown(false);

                    break;
            }
        }
    }

    //Tool System States----------------------------------------------------------------------------

    public void on(){
        intakeOn();
        gateOpen();
        shooterOn();
    }
    public void idle(){
        intakeOff();
        gateClose();
        shooterOn();
    }
    public void off(){
        intakeOff();
        gateClose();
        shooterOff();
    }

    //Full Tool System Update Functions-------------------------------------------------------------
    public void update1(){

        updateIntake();

        updateShooter();

        updateGate();

        updateFlower();
    }
    public void update2(){
        // --- State Switching using Dpad ---
        if (gamepad.dpadUpWasPressed()) {
            currentRobotState = RobotState.SHOOT;
            timer.reset(); // Reset timer right when switching to shoot!
            currentServoState = ServoState.GATE_CLOSED;
        } else if (gamepad.dpadDownWasPressed()) {
            currentRobotState = RobotState.INTAKE;
        } else if (gamepad.dpadLeftWasPressed()) {
            currentRobotState = RobotState.REVERSE;
        } else if (gamepad.dpadRightWasPressed()) {
            currentRobotState = RobotState.OFF;
        }

        // --- State Machine Behavior ---
        switch (currentRobotState) {
            case INTAKE:
                gateClose();      // Keep gate closed
                intakeOn();       // Run intake
                shooterOn();
                break;

            case SHOOT:
                shooterOn();
                intakeOff(); // Shut off intake during shooting

                //250ms alternation loop
                switch (currentServoState) {
                    case GATE_CLOSED:
                        gateClose();
                        if (timer.milliseconds() >= PreShootInterval) {
                            gateOpen(); // Flips open
                            timer.reset();
                            currentServoState = ServoState.GATE_OPEN;
                        }
                        break;

                    case GATE_OPEN:
                        gateOpen();
                        if (timer.milliseconds() >= PostShootInterval) {
                            gateClose(); // Flips closed
                            timer.reset();
                            currentServoState = ServoState.GATE_CLOSED;
                        }
                        break;
                }
                break;

            case REVERSE:
                gateClose();       // Keep gate closed
                intakeOn(true);       // Run intake in Reverse
                break;

            case OFF:
                gateClose();        // Keep gate closed
                intakeOff();        // Intake Off
                shooterOff();      // Shooter off
                break;
        }

        updateFlower();


        // Show telemetry data
        telemetry.addData("Timer", timer.toString());
        telemetry.addData("Robot State", currentRobotState);
        telemetry.addData("Servo State", currentServoState);
        telemetry.addData("Shooter Velocity Target", shooterVelocityTeleOp);
    }
    public void updatePID(){
        pidfTest.tuner(gamepad, telemetry);
        double[] pids = pidfTest.getPID();
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pids[0], pids[1], pids[2], pids[3]));

        updateVelo();

        updateIntake();
        updateGate();
        updateFlower();

        updateShooterPIDF(pidfTest);
    }
}
