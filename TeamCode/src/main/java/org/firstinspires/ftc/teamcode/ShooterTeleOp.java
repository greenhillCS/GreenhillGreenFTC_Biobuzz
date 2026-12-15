package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Catapult control for a goBILDA 5203 Yellow Jacket 312 RPM motor.
 *
 * Controls (gamepad 1):
 *   A = fire (swing 0 -> 45 degrees at full power, then return to 0)
 *   B = re-zero the encoder (use only when the arm is resting at its start position)
 */
@TeleOp(name = "Shooter TeleOp", group = "Catapult")
public class ShooterTeleOp extends LinearOpMode {

    private DcMotorEx shooter;

    @Override
    public void runOpMode() {
        shooter = hardwareMap.get(DcMotorEx.class, "catapult");

        // If the arm swings the wrong way, change this to REVERSE.
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);


        // Arm must be at its 0-degree rest position when the OpMode is initialized.
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setTargetPosition(0);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addData("Status", "Initialized.");
        telemetry.update();

        int velocity = 2000;

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed()){
                velocity += 100;
            }
            if (gamepad1.dpadDownWasPressed()){
                velocity -=100;
            }
            if (gamepad1.dpadRightWasPressed()){
                velocity +=10;
            }
            if (gamepad1.dpadLeftWasPressed()){
                velocity -=10;
            }
            shooter.setVelocity(velocity);

            telemetry.addData("Velocity (setting)", velocity);
            telemetry.addData("Velocity (sensor)", "%.0f", shooter.getVelocity());
            telemetry.update();
        }

        shooter.setPower(0);
    }

}