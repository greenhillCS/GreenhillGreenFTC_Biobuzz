//package org.firstinspires.ftc.teamcode;
//
//
//
//import static com.pedropathing.api.Paths.*;
//
//import com.pedropathing.api.Paths;
//
//
//
//import com.pedropathing.api.PoseFactory;
//
//import com.pedropathing.follower.Follower;
//
//import com.pedropathing.math.Pose;
//
//import com.pedropathing.paths.Path;
//
//import com.pedropathing.ivy.Command;
//
//import com.pedropathing.ivy.Scheduler;
//
//import static com.pedropathing.ivy.Scheduler.schedule;
//
//import static com.pedropathing.ivy.commands.Commands.*;
//
//import static com.pedropathing.ivy.groups.Groups.sequential;
//
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.Servo;
//
////import org.firstinspires.ftc.teamcode.pedro.Constants;
//
//
//@Autonomous(name = "Path_B", group = "Autonomous")
//
//public class Path_B extends LinearOpMode {
//
//    private DcMotorEx shooterWheel = null; //was intakeWheel
//    private DcMotor frontWheel = null; //intake wheel
//    double shooterPower = 1780; //velocity for shooter
//    private Servo gate = null; //controls gate
//    boolean runShooter = false; // controls toggle shooter
//    boolean runIntake = false; //controls toggle intake
//    int gateClosed = 1;
//    int gateOpen = 0;
//
//    private Follower follower;
//
//
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//
//
//    private final Pose start = poseFactory.of(61.1548, 133.2623, 90);
//
//    private final Pose path1 = poseFactory.of(59.6084, 23.6284, 90);
//
//    private final Pose point2Start = poseFactory.of(59.6084, 23.6284, 90);
//
//    private final Pose point2 = poseFactory.of(9.7395, 96.4964, 180);
//
//    private final Pose point2Control1 = poseFactory.of(25.8652, 35.02, 0);
//
//
//
//    // Autonomous routine
//
//    public Command autoRoutine() {
//
//        return sequential(
//
//                instant(() -> shooterWheel.setVelocity(shooterPower)),
//                waitMs(8000),
//                instant(() -> gate.setPosition(gateOpen)),
//                waitMs(5000),
//                follow(follower, path1()),
//
//                follow(follower, path2())
//
//        );
//
//    }
//
//
//
//    @Override
//
//    public void runOpMode() {
//
//        gate = hardwareMap.get(Servo.class, "gate_servo");
//        shooterWheel = hardwareMap.get(DcMotorEx.class, "wheel_intake");
//        frontWheel = hardwareMap.get(DcMotor.class, "wheel_front");
//        Scheduler.reset();
//        follower = Constants.create(hardwareMap);
//        follower.setPose(start);
//        follower.update();
//        waitForStart();
//
//        schedule(autoRoutine());
//
//
//
//        while (opModeIsActive()) {
//
//            follower.update();
//
//            Scheduler.execute();
//
//
//
//            telemetry.addData("x", follower.pose().x());
//
//            telemetry.addData("y", follower.pose().y());
//
//            telemetry.addData("heading", follower.pose().heading());
//
//
//
//            if (follower.currentPath() != null) {
//
//                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
//
//                telemetry.addData("Path number", follower.pathIndex());
//
//            }
//
//
//
//            telemetry.update();
//
//        }
//
//    }
//
//
//
//    public Path path1() {
//
//        return Paths.line(start, path1).linear(start, path1);
//
//    }
//
//
//
//    public Path path2() {
//
//        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
//
//    }
//
//}