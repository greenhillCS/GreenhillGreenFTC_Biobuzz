package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("back_left_drive");
        c.frontRightName.set("back_right_drive");
        c.backLeftName.set("front_left_drive");
        c.backRightName.set("front_right_drive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(-0.5587438147837721);
        c.yPodOffset.set(-0.8096300710843304);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.31594222329747734);
                Controller secondaryTranslationalForward = Controller.proportional(0.11673220937673041);
                Controller primaryTranslationalLateral = Controller.proportional(0.449903102108121);
                Controller secondaryTranslationalLateral = Controller.proportional(0.16622717459665678);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011829260635963656));
                c.brake.set(Controller.proportionalFeedforward(0.010054871540569107));

                c.headingFeedback.set(Controller.proportional(4.4355369186680464));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.058766237271139415, 0.003763653397482509));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09021933494507636, 0.09510037394519481));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015271148998611285, 0.0011854587117120766));

                c.maxAchievableForwardVelocity.set(81.78128147846425);
                c.maxAchievableStrafeVelocity.set(68.86178097708526);
                c.naturalForwardDeceleration.set(28.220437530652827);
                c.naturalStrafeDeceleration.set(59.55217567711233);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}