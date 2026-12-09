package org.firstinspires.ftc.teamcode.Autons;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.HelperClasses.TejToolClass;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Position_Storage;

@Autonomous(name = "Ballsy_Auton_A_Guaranteed", group = "Autonomous")
public class Ballsy_Auton_A_Guaranteed extends LinearOpMode {

    private TejToolClass tools;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(55.7628, 9.7, -90);
    private final Pose path1 = poseFactory.of(8.6, 9.7, -90);
    private final Pose path1Control1 = poseFactory.of(34.3896, 40.5975, 0);
    private final Pose path1Control2 = poseFactory.of(8.5531, 47.2267, 0);
    private final Pose point2Start = poseFactory.of(8.6, 9.7, -90);
    private final Pose point2 = poseFactory.of(52, 124.0713, 105);
    private final Pose point2Control1 = poseFactory.of(41.7731, 39.1832, 0);
    private final Pose point2Control2 = poseFactory.of(7.8023, 128.4381, 0);
    private final Pose point2Control3 = poseFactory.of(60.3396, 104.2684, 0);
    private final Pose point3Start = poseFactory.of(52, 124.0713, 118);
    private final Pose point3 = poseFactory.of(47, 128, 90);
    private final Pose point4Start = poseFactory.of(47, 128, 90);
    private final Pose point4 = poseFactory.of(52, 124.0713, 105);
    private final Pose point5Start = poseFactory.of(52, 124.0713, 118);
    private final Pose point5 = poseFactory.of(14.3058, 46.7523, 180);
    private final Pose point5Control1 = poseFactory.of(14.8792, 109.7052, 0);
    private final Pose point5Control2 = poseFactory.of(41.2873, 43.2909, 0);
    private final Pose point6Start = poseFactory.of(14.3058, 46.7523, 180);
    private final Pose point6 = poseFactory.of(52.0476, 124.0974, 105);
    private final Pose point6Control1 = poseFactory.of(41.3569, 43.1476, 0);
    private final Pose point6Control2 = poseFactory.of(14.79, 110.1485, 0);
    private final Pose point7Start = poseFactory.of(52.0476, 124.0974, 105);
    private final Pose point7 = poseFactory.of(15, 96, 0);
    private final Pose point7Control1 = poseFactory.of(45.0148, 97.2263, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> tools.shooterOn(true)),
                waitMs(2000),
                instant(() -> tools.gateOpen()),
                waitMs(1500),
                instant(() -> tools.gateClose()),

                instant(() -> tools.intakeOn()),
                follow(follower, path1()),
                waitMs(500),

                parallel(instant(() -> tools.flowerDown()), follow(follower, path2())),
                instant(()->tools.intakeOff()),
                waitMs(1000),
                instant(() -> tools.gateOpen()),
                waitMs(2000),
                instant(()->tools.gateClose()),
                instant(() -> tools.intakeOn()),
                instant(() -> tools.shooterOn()),
                follow(follower,path3()),
                waitMs(2000),
                follow(follower,path4()),
                instant(()->tools.gateOpen()),
                waitMs(1500),
                instant(() -> tools.gateClose()),

                follow(follower, path5()),
                waitMs(1000),
                parallel(follow(follower, path6()), instant(() -> tools.flowerUp())),
                waitMs(1000),
                instant(() -> tools.intakeOff()),
                instant(() -> tools.gateOpen()),
                waitMs(1500),
                instant(() -> tools.gateClose()),
                follow(follower, path7()),
                instant(() -> tools.shooterOff())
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
        return Paths.curve(start, path1Control1, path1Control2, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2Control2, point2Control3, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5Control2, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6Control2, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7).linear(point7Start, point7);
    }
}











