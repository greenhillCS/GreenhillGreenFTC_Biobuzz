package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("front_left_drive");
        c.frontRightName.set("front_right_drive");
        c.backLeftName.set("back_left_drive");
        c.backRightName.set("back_right_drive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-8.452227735143948);
        c.yPodOffset.set(0.5910298580259788);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3200964565433843);
                Controller secondaryTranslationalForward = Controller.proportional(0.1182670875579363);
                Controller primaryTranslationalLateral = Controller.proportional(0.34864170543189466);
                Controller secondaryTranslationalLateral = Controller.proportional(0.12881379427914294);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.017881527508307737));
                c.brake.set(Controller.proportionalFeedforward(0.015199298382061577));

                c.headingFeedback.set(Controller.proportional(4.480328473479263));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.045081594448030386, 0.005394687641539055));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08606516544173853, 0.08618837854333287));
                c.quadraticBrakeCoefficients.set(Matrix.diag(8.775924759935543E-4, 5.657268794561565E-4));

                c.maxAchievableForwardVelocity.set(57.97251450289336);
                c.maxAchievableStrafeVelocity.set(51.60719441891795);
                c.naturalForwardDeceleration.set(40.943354337164116);
                c.naturalStrafeDeceleration.set(64.78496194333069);
            }
    );
}