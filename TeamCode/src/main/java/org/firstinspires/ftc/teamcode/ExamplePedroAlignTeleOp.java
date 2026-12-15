package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.TeacherBotConstants;

/**
 * Pedro Pathing drives the robot close (using the Pinpoint), then the Limelight
 * fine-tunes heading and distance using two AprilTags.
 *
 *   A = line up on tag pair ONE
 *   Y = line up on tag pair TWO
 *   B = cancel, back to manual
 *   Left stick X still strafes while the camera is aligning.
 */
@TeleOp(name = "Pedro + Limelight Align")
public class ExamplePedroAlignTeleOp extends OpMode {

    // ---- Tag pairs: (tag A id, tag B id, distance inches, heading deg) ----
    private static final AprilTagAutoAlign.AlignTarget TARGET_ONE =
            new AprilTagAutoAlign.AlignTarget(11, 12, 200, 0);
    private static final AprilTagAutoAlign.AlignTarget TARGET_TWO =
            new AprilTagAutoAlign.AlignTarget(13, 14, 200, 0);

    // ---- Where Pedro drives before handing off to the camera (field coords, inches) ----
    // Pick spots where both tags of the pair will be in view. Set to null to skip pathing.
    // The camera is on the BACK, so the heading here should point the robot's back at the tags.
    private static final Pose APPROACH_ONE = new Pose(72, 30, Math.toRadians(90));
    private static final Pose APPROACH_TWO = new Pose(72, 114, Math.toRadians(270));

    // Use the pose your autonomous ended at, if you pass it over
    private static final Pose START_POSE = new Pose(72, 72, Math.toRadians(90));

    private static final double LOST_TAGS_TIMEOUT_S = 1.5;  // give up if tags not seen this long
    private static final double SETTLE_TIME_S = 0.3;        // must stay on target this long

    private enum Mode { MANUAL, PATHING, ALIGNING }

    private Follower follower;
    private AprilTagAutoAlign aligner;
    private Mode mode = Mode.MANUAL;
    private AprilTagAutoAlign.AlignTarget activeTarget = null;
    private final ElapsedTime lostTagsTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private String lastMessage = "";

    private boolean prevA = false, prevY = false;

    @Override
    public void init() {
        follower = TeacherBotConstants.create(hardwareMap);
        follower.setPose(START_POSE);
        aligner = new AprilTagAutoAlign(hardwareMap);
        aligner.start();
    }

    @Override
    public void start() {

    }

    @Override
    public void loop() {
        follower.update();

        // ---- Buttons (trigger once per press) ----
        boolean a = gamepad1.a, y = gamepad1.y;
        if (a && !prevA) beginAlign(TARGET_ONE, APPROACH_ONE);
        if (y && !prevY) beginAlign(TARGET_TWO, APPROACH_TWO);
        prevA = a;
        prevY = y;
        if (gamepad1.b) cancel("Cancelled");

        AprilTagAutoAlign.DriveCommand cmd = null;

        switch (mode) {
            case MANUAL:
                // Pedro convention: forward +, strafe + = left, turn + = CCW
                follower.manual(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        -gamepad1.right_stick_x);
                break;

            case PATHING:
                if (!follower.isBusy()) {
                    follower.update();
                    startCameraAlign();
                }
                break;

            case ALIGNING:
                cmd = aligner.update(activeTarget);
                // Camera controls forward + turn, driver controls strafe.
                // Convert to Pedro's convention (turn + = CCW).
                follower.manual(cmd.forward, -gamepad1.left_stick_x, -cmd.turn);

                if (cmd.isDriving()) lostTagsTimer.reset();
                else if (lostTagsTimer.seconds() > LOST_TAGS_TIMEOUT_S) {
                    cancel("Gave up: " + cmd.status);
                }

                if (!cmd.atTarget) settleTimer.reset();
                else if (settleTimer.seconds() > SETTLE_TIME_S) {
                    cancel("Aligned!");
                    gamepad1.rumble(300);
                }
                break;
        }

        // ---- Telemetry ----
        telemetry.addData("Mode", mode);
        telemetry.addData("Message", lastMessage);
        Pose p = follower.pose();
        telemetry.addData("Pedro pose", "x=%.1f  y=%.1f  h=%.1f°",
                p.x(), p.y(), Math.toDegrees(p.heading()));
        if (cmd != null) {
            telemetry.addData("Status", cmd.status);
            telemetry.addData("Distance (in)", "%.1f", cmd.distanceIn);
            telemetry.addData("Heading to tags (deg)", "%.1f", cmd.headingDeg);
            telemetry.addData("Tag A rotation / upright", "%.0f° / %b", cmd.tagARotationDeg, cmd.tagAUpright);
            telemetry.addData("Tag B rotation / upright", "%.0f° / %b", cmd.tagBRotationDeg, cmd.tagBUpright);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        aligner.stop();
    }

    private void beginAlign(AprilTagAutoAlign.AlignTarget target, Pose approach) {
        activeTarget = target;
        aligner.reset();

        // If both tags are already in view and upright, skip the path
        AprilTagAutoAlign.DriveCommand peek = aligner.update(target);
        if (peek.isDriving() || approach == null) {
            startCameraAlign();
            return;
        }

        PathChain path = follower.pathBuilder()
                .addPath(new BezierLine(follower.getPose(), approach))
                .setLinearHeadingInterpolation(follower.getPose().getHeading(), approach.getHeading())
                .build();
        follower.followPath(path);
        mode = Mode.PATHING;
        lastMessage = "Driving to approach point";
    }

    private void startCameraAlign() {
        mode = Mode.ALIGNING;
        lostTagsTimer.reset();
        settleTimer.reset();
        lastMessage = "Camera aligning";
    }

    private void cancel(String message) {
        if (mode == Mode.PATHING) follower.breakFollowing();
        if (mode != Mode.MANUAL) follower.startTeleopDrive();
        mode = Mode.MANUAL;
        activeTarget = null;
        lastMessage = message;
    }
}