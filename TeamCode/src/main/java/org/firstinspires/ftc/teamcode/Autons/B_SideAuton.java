package org.firstinspires.ftc.teamcode.Autons;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.HelperClasses.TejToolClass;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Position_Storage;

@Autonomous(name = "B_SideAuton", group = "Autonomous")
public class B_SideAuton extends LinearOpMode {

    private TejToolClass tools;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(60.1564, 132.435, 90);
    private final Pose path1 = poseFactory.of(11.9094, 46.5466, 180);
    private final Pose path1Control1 = poseFactory.of(54.6057, 2.6915, 0);
    private final Pose path1Control2 = poseFactory.of(76.9342, 15.3804, 0);
    private final Pose path1Control3 = poseFactory.of(32.2669, 37.5539, 0);
    private final Pose path1Segment1Start = poseFactory.of(11.9094, 46.5466, 90);
    private final Pose path1Segment1End = poseFactory.of(11.9094, 46.5466, 90);
    private final Pose path1Segment2Start = poseFactory.of(11.9094, 46.5466, 90);
    private final Pose path1Segment2End = poseFactory.of(11.9094, 46.5466, 180);
    private final Pose path1Segment3Start = poseFactory.of(11.9094, 46.5466, 180);
    private final Pose path1Segment3End = poseFactory.of(11.9094, 46.5466, 180);
    private final Pose point2Start = poseFactory.of(11.9094, 46.5466, 180);
    private final Pose point2 = poseFactory.of(54.4086, 10.2114, 270);
    private final Pose point2Control1 = poseFactory.of(45.7888, 39.5405, 0);
    private final Pose point3Start = poseFactory.of(54.4086, 10.2114, 270);
    private final Pose point3 = poseFactory.of(12.5174, 93.9625, 0);
    private final Pose point3Control1 = poseFactory.of(21.821, 16.8544, 0);
    private final Pose point3Control2 = poseFactory.of(33.1641, 94.0129, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> tools.shooterOn(true)),
                waitMs(6000),
                instant(()->tools.gateOpen()),
                waitMs(1500),

                instant(()->tools.gateClose()),
                instant(()->tools.flowerDown()),
                instant(()->tools.intakeOn()),
                follow(follower, path1()),
                waitMs(1000),

                parallel(follow(follower, path2()), instant(()->tools.flowerUp())),
                instant(()->tools.intakeOff()),
                waitMs(1000),
                instant(()->tools.gateOpen()),
                waitMs(1500),
                instant(()->tools.gateClose()),

                follow(follower, path3()),
                instant(() -> tools.shooterOff())
        );
    }

    @Override
    public void runOpMode() {
        tools = new TejToolClass(hardwareMap, gamepad1, telemetry);
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            Position_Storage.pos = new Pose((double) follower.pose().x(), (double) follower.pose().y(), (double) follower.pose().heading());
            follower.update();
            tools.updateShooterAuton();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1Control2, path1Control3, path1).heading(Interpolator.piecewise().until(0.6868, Interpolator.linear(path1Segment1Start, path1Segment1End)).until(0.9226, Interpolator.linear(path1Segment2Start, path1Segment2End)).until(1, Interpolator.linear(path1Segment3Start, path1Segment3End)));
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3Control2, point3).linear(point3Start, point3);
    }

}
