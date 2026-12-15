package org.firstinspires.ftc.teamcode.TeleOps;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.HelperClasses.TejPathClass;
import org.firstinspires.ftc.teamcode.HelperClasses.TejToolClass;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Position_Storage;

import java.util.List;


@TeleOp(name="TejTeleopAprilTag", group="Linear OpMode")

public class TejTeleopAprilTag extends LinearOpMode {

    private ElapsedTime runtime = new ElapsedTime();
    private Follower follower;

    private Pose robotPose;

    private TejToolClass tools;

    final double SPEED_GAIN  =  0.04  ;   //  Forward Speed Control "Gain". eg: Ramp up to 50% power at a 25 inch error.   (0.50 / 25.0)
    final double STRAFE_GAIN =  0.03 ;   //  Strafe Speed Control "Gain".  eg: Ramp up to 25% power at a 25 degree Yaw error.   (0.25 / 25.0)
    final double TURN_GAIN   =  0.02  ;   //  Turn Control "Gain".  eg: Ramp up to 25% power at a 25 degree error. (0.25 / 25.0)

    final double MAX_AUTO_SPEED = 0.5;   //  Clip the approach speed to this max value (adjust for your robot)
    final double MAX_AUTO_STRAFE= 0.5;   //  Clip the approach speed to this max value (adjust for your robot)
    final double MAX_AUTO_TURN  = 0.3;   //  Clip the turn speed to this max value (adjust for your robot)

    private static final boolean USE_WEBCAM = true;  // Set true to use a webcam, or false for a phone camera
    private static final int DESIRED_TAG_ID = 34;     // Choose the tag you want to approach or set to -1 for ANY tag.


    double DESIRED_DISTANCE = 27.0; //  this is how close the camera should get to the target (inches)
    double DESIRED_YAW = 0;
    double DESIRED_HEADING = 0;

    @Override
    public void runOpMode() {

        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100); // This sets how often we ask Limelight for data (100 times per second)
        limelight.start(); // This tells Limelight to start looking!
        limelight.pipelineSwitch(0); // Switch to pipeline number

        follower = Constants.create(hardwareMap);
        follower.setPose(Position_Storage.pos);
        follower.update();

        tools = new TejToolClass(hardwareMap, gamepad1, telemetry);

        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {

            double forward = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;



            Position_Storage.pos = new Pose((double) follower.pose().x(), (double) follower.pose().y(), (double) follower.pose().heading());


            tools.update1();


            if(gamepad1.dpad_up){
                LLResult result = limelight.getLatestResult();
                if (result != null && result.isValid()) {
                    double tx = result.getTx(); // How far left or right the target is (degrees)
                    double ty = result.getTy(); // How far up or down the target is (degrees)
                    double ta = result.getTa(); // How big the target looks (0%-100% of the image)
                    double yawError = 0;
                    double headingError = 0;
                    double rangeError = 0;
                    double variance = 100;
                    double range = 0;
                    double heading = 0;
                    double yaw = 0;
                    List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
                    for (LLResultTypes.FiducialResult fiducial : fiducials) {
                        int id = fiducial.getFiducialId(); // The ID number of the fiducial
                        double x = fiducial.getTargetXDegrees(); // Where it is (left-right)
                        double y = fiducial.getTargetYDegrees(); // Where it is (up-down)
                        Pose3D pose = fiducial.getTargetPoseCameraSpace();
                        if (32 == id){
                            range = pose.getPosition().z * 39.3701;
                            yaw = pose.getOrientation().getPitch(AngleUnit.DEGREES) * -1;
                            heading = tx;

                            DESIRED_YAW = Math.max(-30, Math.min(30, yaw));

                            yawError = yaw - DESIRED_YAW;
                            headingError =  heading - DESIRED_HEADING;
                            rangeError = range - DESIRED_DISTANCE;
                            variance = Math.abs(yawError) + Math.abs(headingError) + Math.abs(rangeError);

                        }else{
                            telemetry.addData("wrong tag", "looking for Tag");
                            range = 0;
                            heading = 0;
                            yaw = 0;
                            headingError = 10;
                            rangeError = 0;
                            yawError = 0;
                        }


                        telemetry.addData("Variance", variance);
                        telemetry.addData("Range", range);
                        telemetry.addData("Heading", heading);
                        telemetry.addData("Yaw", yaw);
                        telemetry.addData("Range Error", rangeError);
                        telemetry.addData("Heading Error", headingError);
                        telemetry.addData("Yaw Error", yawError);

                    }
                    // Use the speed and turn "gains" to calculate how we want the robot to move.
                    forward  = Range.clip(rangeError * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
                    turn   = Range.clip(headingError * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN) ;
                    lateral = Range.clip(-yawError * STRAFE_GAIN, -MAX_AUTO_STRAFE, MAX_AUTO_STRAFE);

                } else {
                    forward= 0.0;
                    lateral = 0.0;
                    turn = 0.15;
                    telemetry.addData("Limelight", "No Targets");
                }

                // If Left Bumper is being pressed, AND we have found the desired target, Drive to target Automatically .
                if (gamepad1.left_bumper) {
                    // drive using manual POV Joystick mode.  Slow things down to make the robot more controlable.
                    forward  = -gamepad1.left_stick_y  / 2.0;  // Reduce drive rate to 50%.
                    lateral = -gamepad1.left_stick_x  / 2.0;  // Reduce strafe rate to 50%.
                    turn   = gamepad1.right_stick_x / 3.0;  // Reduce turn rate to 33%.
                    telemetry.addData("Manual","Drive %5.2f, Strafe %5.2f, Turn %5.2f ", forward, lateral, turn);

                }else{
                    telemetry.addData("Auto","Drive %5.2f, Strafe %5.2f, Turn %5.2f ", forward, lateral, turn);
                }

                telemetry.update();

                // Apply desired axes motions to the drivetrain.
                sleep(10);
            }

            ManualDrive.driveOrHold(
                    follower,
                    forward,
                    lateral,
                    turn
            );

            follower.update();

            robotPose = follower.pose();

            telemetry.addData("Robot X", robotPose.x());
            telemetry.addData("Robot Y", robotPose.y());
            telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
            telemetry.addData("Status", "Run Time: " + runtime.toString());

            telemetry.update();
        }
    }}
