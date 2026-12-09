///* Copyright (c) 2021 FIRST. All rights reserved.
// *
// * Redistribution and use in source and binary forms, with or without modification,
// * are permitted (subject to the limitations in the disclaimer below) provided that
// * the following conditions are met:
// *
// * Redistributions of source code must retain the above copyright notice, this list
// * of conditions and the following disclaimer.
// *
// * Redistributions in binary form must reproduce the above copyright notice, this
// * list of conditions and the following disclaimer in the documentation and/or
// * other materials provided with the distribution.
// *
// * Neither the name of FIRST nor the names of its contributors may be used to endorse or
// * promote products derived from this software without specific prior written permission.
// *
// * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
// * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
// * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
// */
//
//package org.firstinspires.ftc.teamcode.pedro;
//
//import static com.pedropathing.ivy.commands.Commands.waitMs;
//
//import com.pedropathing.api.Paths;
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.qualcomm.robotcore.eventloop.opmode.Disabled;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.Servo;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.util.ElapsedTime;
//import com.sun.tools.javac.util.Constants;
//
//
//@TeleOp(name="autoTeleop", group="Linear OpMode")
//
//public class autoTeleop extends LinearOpMode {
//
//    // Declare OpMode members for each of the 4 motors.
//    private ElapsedTime runtime = new ElapsedTime();
//    private DcMotor frontLeftDrive = null;
//    private DcMotor backLeftDrive = null;
//    private DcMotor frontRightDrive = null;
//    private DcMotor backRightDrive = null;
//    private DcMotorEx shooterWheel = null; //was intakeWheel
//    private DcMotor frontWheel = null;
//    double shooterPower = 1780;
//    private Servo gate = null;
//    boolean runShooter = false; // controls toggle shooter
//    boolean runIntake = false; //controls toggle intake
//    ElapsedTime gateTimer;
//    int gateClosed = 1;
//    int gateOpen = 0;
//
//    private Follower follower;
//
//    @Override
//    public void runOpMode() {
//        gateTimer = new ElapsedTime(0);
//        // Initialize the hardware variables. Note that the strings used here must correspond
//        // to the names assigned during the robot configuration step on the DS or RC devices.
////        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
////        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
////        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
////        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
//        gate = hardwareMap.get(Servo.class, "gate_servo");
//        shooterWheel = hardwareMap.get(DcMotorEx.class, "wheel_intake");
//        frontWheel = hardwareMap.get(DcMotor.class, "wheel_front");
//
//        // ########################################################################################
//        // !!!            IMPORTANT Drive Information. Test your motor directions.            !!!!!
//        // ########################################################################################
//        // Most robots need the motors on one side to be reversed to drive forward.
//        // The motor reversals shown here are for a "direct drive" robot (the wheels turn the same direction as the motor shaft)
//        // If your robot has additional gear reductions or uses a right-angled drive, it's important to ensure
//        // that your motors are turning in the correct direction.  So, start out with the reversals here, BUT
//        // when you first test your robot, push the left joystick forward and observe the direction the wheels turn.
//        // Reverse the direction (flip FORWARD <-> REVERSE ) of any wheel that runs backward
//        // Keep testing until ALL the wheels move the robot forward when you push the left joystick forward.
////        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
////        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
////        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
////        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
//
//        follower = Constants.create(hardwareMap);
//        // Wait for the game to start (driver presses START)
//        telemetry.addData("Status", "Initialized");
//        telemetry.update();
//
//        waitForStart();
//        runtime.reset();
//
//        // run until the end of the match (driver presses STOP)
//        while (opModeIsActive()) {
//            double max;
//
//            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
//            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
//            double lateral =  -gamepad1.left_stick_x;
//            double yaw     =  -gamepad1.right_stick_x;
//
//
//            // Combine the joystick requests for each axis-motion to determine each wheel's power.
//            // Set up a variable for each drive wheel to save the power level for telemetry.
////            double frontLeftPower  = axial + lateral + yaw;
////            double frontRightPower = axial - lateral - yaw;
////            double backLeftPower   = axial - lateral + yaw;
////            double backRightPower  = axial + lateral - yaw;
//
//            // Normalize the values so no wheel power exceeds 100%
//            // This ensures that the robot maintains the desired motion.
////            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
////            max = Math.max(max, Math.abs(backLeftPower));
////            max = Math.max(max, Math.abs(backRightPower));
////
////            if (max > 1.0) {
////                frontLeftPower  /= max;
////                frontRightPower /= max;
////                backLeftPower   /= max;
////                backRightPower  /= max;
////            }
//
//            // This is test code:
//            //
//            // Uncomment the following code to test your motor directions.
//            // Each button should make the corresponding motor run FORWARD.
//            //   1) First get all the motors to take to correct positions on the robot
//            //      by adjusting your Robot Configuration if necessary.
//            //   2) Then make sure they run in the correct direction by modifying the
//            //      the setDirection() calls above.
//            // Once the correct motors move in the correct direction re-comment this code.
//
//            /*
//            frontLeftPower  = gamepad1.x ? 1.0 : 0.0;  // X gamepad
//            backLeftPower   = gamepad1.a ? 1.0 : 0.0;  // A gamepad
//            frontRightPower = gamepad1.y ? 1.0 : 0.0;  // Y gamepad
//            backRightPower  = gamepad1.b ? 1.0 : 0.0;  // B gamepad
//            */
//
//            // Send calculated power to wheels
////            frontLeftDrive.setPower(frontLeftPower);
////            frontRightDrive.setPower(frontRightPower);
////            backLeftDrive.setPower(backLeftPower);
////            backRightDrive.setPower(backRightPower);
//
//            if (gamepad1.rightBumperWasPressed()){
//                shooterPower += 10;
//            }
//            if (gamepad1.leftBumperWasPressed()){
//                shooterPower -= 10;
//            }
//            if(runShooter){
//                shooterWheel.setVelocity(shooterPower);
//            }else{
//                shooterWheel.setPower(0);
//            }
//            if(runIntake){
//                frontWheel.setPower(1);
//            }
//            else{
//                frontWheel.setPower(0);
//            }
//            if(gamepad1.yWasPressed()){
//                runIntake = !runIntake;
//            }
//
//            if (gamepad1.xWasPressed()){
//                runShooter = !runShooter;
//            }
//
//
//            if(gamepad1.a){
//                gate.setPosition(gateOpen);
//                gateTimer.reset();
//            }
//            if(gamepad1.b){
//                gate.setPosition(gateClosed);
//            }
//            if (gateTimer.seconds() > 5){
//                gate.setPosition(gateClosed);
//            }
//            if (gamepad1.dpad_down){
//                Pose curPos = follower.pose();
//                follower.follow(path1(curPos)); //make path
//            }else{
//                follower.manual(axial, lateral, yaw);
//
//            }
//            follower.update();
//
//            telemetry.addData("Pose", follower.pose().toString());
//            telemetry.addData("Intake Power: ", shooterPower);
//            // Show the elapsed game time and wheel power.
//            telemetry.addData("Status", "Run Time: " + runtime.toString());
////            telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
////            telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
//            telemetry.addData(" Power: " , runShooter);
//            // telemetry.addData(" GateOn: " )
//            telemetry.update();
//
//        }
//    }
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    private final Pose start = poseFactory.of(56, 8, 270);
//
//    public Path path1(Pose curPos) {
//        return Paths.line(curPos, start).linear(curPos, start);
//    }
//
//}
//
//
