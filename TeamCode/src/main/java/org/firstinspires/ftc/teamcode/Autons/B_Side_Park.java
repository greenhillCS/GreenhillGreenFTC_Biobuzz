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

import org.firstinspires.ftc.teamcode.HelperClasses.TejToolClass;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Position_Storage;

@Autonomous(group = "Park", name = "B Side Park")
public class B_Side_Park extends LinearOpMode {
    private Follower follower;
    private TejToolClass tools;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(62, 131.3, 90);
    private final Pose path1 = poseFactory.of(15, 120, 180);
    private final Pose path1Control1 = poseFactory.of(62, 120, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> tools.shooterOn(true)),
                waitMs(15000),
                instant(() -> tools.gateOpen()),
                waitMs(2000),
                parallel(instant(() -> tools.gateClose()), follow(follower, path1())),
                instant(() -> tools.off())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        tools = new TejToolClass(hardwareMap, gamepad1, telemetry);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            Position_Storage.pos = new Pose((double) follower.pose().x(), (double) follower.pose().y(), (double) follower.pose().heading());
            follower.update();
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
        return Paths.curve(start, path1Control1, path1).reverseTangent();
    }
}
