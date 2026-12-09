//package org.firstinspires.ftc.teamcode.pedro;
//
//import com.pedropathing.api.Paths;
//
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.commands.Commands.*;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.Servo;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import java.util.function.BooleanSupplier;
//
//@Autonomous(name = "Path_A", group = "Autonomous")
//public class Path_A extends LinearOpMode {
//
//    private DcMotorEx shooterWheel = null; //was intakeWheel
//    private DcMotor frontWheel = null; //intake wheel
//    double shooterPower = 1780; //velocity for shooter
//    private Servo gate = null; //controls gate
//    boolean runShooter = false; // controls toggle shooter
//    boolean runIntake = false; //controls toggle intake
//
//    int gateClosed = 1;
//    int gateOpen = 0;
//    //commands
//    Command startShooter = Command.build()
//            .setStart(() -> shooterWheel.setVelocity(shooterPower))
//            .setExecute(() -> {
//                runShooter = true;
//            });
//    ElapsedTime t = new ElapsedTime();
//    BooleanSupplier time = new BooleanSupplier() {
//        @Override
//        public boolean getAsBoolean() {
//            return t.seconds() > 3;
//        }
//    };
//            Command shooterTimer = Command.build() //starts shooter and holds robot in position
//                    .setStart(() -> {
//                        t.reset();
//
//                    })
//                    .setEnd((time) ->{
//
//                    });
//            Command servoOpen = Command.build()
//                    .setStart(() -> {
//                        gate.setPosition(1);
//                    });
//    Command servoCLosed = Command.build()
//            .setStart(() -> {
//                gate.setPosition(1);
//            });
//                    Command gateTimer = Command.build() //starts shooter and holds robot in position
//                            .setStart(() -> {
//                                t.reset();
//                            })
//                            .setEnd((time) -> gate.setPosition(0));
//    private Follower follower;
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    private final Pose start = poseFactory.of(56, 8, 270);
//    private final Pose point1 = poseFactory.of(10.4385, 28.2737, 270);
//    private final Pose point2Start = poseFactory.of(10.4385, 28.2737, 270);
//    private final Pose point2 = poseFactory.of(10.2459, 9.4002, 270);
//    private final Pose point3Start = poseFactory.of(10.2459, 9.4002, 270);
//    private final Pose point3 = poseFactory.of(34.1507, 102.7609, 90);
//    private final Pose point4Start = poseFactory.of(34.1507, 102.7609, 90);
//    private final Pose point4 = poseFactory.of(59.102, 109.0947, 90);
//    private final Pose point5Start = poseFactory.of(59.102, 109.0947, 90);
//    private final Pose point5 = poseFactory.of(60.7933, 132.0128, 90);
//    private final Pose point6Start = poseFactory.of(60.7933, 132.0128, 90);
//    private final Pose point6 = poseFactory.of(61.8561, 116.6621, 90);
//    private final Pose point7Start = poseFactory.of(61.8561, 116.6621, 90);
//    private final Pose point7 = poseFactory.of(11.3679, 115.6202, 90);
//    // Autonomous routine
//    public Command autoRoutine() {
//
//        return sequential(
//                instant(() -> gate.setPosition(gateClosed)),
//                instant(() -> shooterWheel.setVelocity(shooterPower)),
//                waitMs(6000), // this adds a delay in this position
//                instant(() -> gate.setPosition(gateOpen)),
//                waitMs(500), // this adds a delay in this position
//                instant(() -> gate.setPosition(gateClosed)),
//                //shoots 1 balls then waits 1 seconds
//                waitMs(2000),
//                instant(() -> gate.setPosition(gateOpen)),
//                waitMs(500), // this adds a delay in this position
//                instant(() -> gate.setPosition(gateClosed)),
//                //shoot 2 more balls then goes on with path
//                waitMs(2000),
//                instant(() -> gate.setPosition(gateOpen)),
//                waitMs(500), // this adds a delay in this position
//                instant(() -> gate.setPosition(gateClosed)),
//                instant(() -> frontWheel.setPower(1)),
//                waitMs(2000),
//                //shoot 2 more balls then goes on with path
//                waitMs(2000),
//                instant(() -> gate.setPosition(gateOpen)),
//                waitMs(500), // this adds a delay in this position
//                instant(() -> gate.setPosition(gateClosed)),
//                //shoot 2 more balls then goes on with path
//                waitMs(2000),
//                follow(follower, path1()),
//                instant(() -> frontWheel.setPower(1)),
//                follow(follower, path2()),
//                waitMs(2000), // this adds a delay in this position
//                follow(follower, path3()),
//                instant(() -> frontWheel.setPower(0)),
//                follow(follower, path4()),
//                follow(follower, path5()),
//                instant(() -> gate.setPosition(0)),
//                waitMs(5000), // this adds a delay in this position
//                instant(() -> gate.setPosition(gateClosed)),
//                follow(follower, path6()),
//                follow(follower, path7())
//        );
//    }
//
//    @Override
//    public void runOpMode() {
//        // hardware map stuff for servo, intake and shooter mototrs
//        gate = hardwareMap.get(Servo.class, "gate_servo");
//        shooterWheel = hardwareMap.get(DcMotorEx.class, "wheel_intake");
//        frontWheel = hardwareMap.get(DcMotor.class, "wheel_front");
//        Scheduler.reset();
//        follower = Constants.create(hardwareMap);
//        follower.setPose(start);
//        follower.update();
//
//        waitForStart();
//        schedule(autoRoutine());
//
//        while (opModeIsActive()) {
//            follower.update();
//            Scheduler.execute();
//
//            telemetry.addData("x", follower.pose().x());
//            telemetry.addData("y", follower.pose().y());
//            telemetry.addData("heading", follower.pose().heading());
//
//            if (follower.currentPath() != null) {
//                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
//                telemetry.addData("Path number", follower.pathIndex());
//            }
//
//            telemetry.update();
//        }
//    }
//
//    public Path path1() {
//        return Paths.line(start, point1).linear(start, point1);
//    }
//
//    public Path path2() {
//        return Paths.line(point2Start, point2).linear(point2Start, point2);
//    }
//
//    public Path path3() {
//        return Paths.line(point3Start, point3).linear(point3Start, point3);
//    }
//
//    public Path path4() {
//        return Paths.line(point4Start, point4).linear(point4Start, point4);
//    }
//
//    public Path path5() {
//        return Paths.line(point5Start, point5).linear(point5Start, point5);
//    }
//
//    public Path path6() {
//        return Paths.line(point6Start, point6).linear(point6Start, point6);
//    }
//
//    public Path path7() {
//        return Paths.line(point7Start, point7).linear(point7Start, point7);
//    }
//}
