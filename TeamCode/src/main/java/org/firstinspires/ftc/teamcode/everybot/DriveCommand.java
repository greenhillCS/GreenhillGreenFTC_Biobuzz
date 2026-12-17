package org.firstinspires.ftc.teamcode.everybot;

/**
 * What the aligner wants the robot to do this loop, plus info for telemetry.
 *
 * Conventions (robot-centric, range -1..1):
 *   forward  + = drive forward
 *   strafe   + = strafe right   (always 0 - the driver strafes)
 *   turn     + = rotate clockwise
 */
public class DriveCommand {
    public double forward = 0, strafe = 0, turn = 0;
    public AlignStatus status = AlignStatus.NO_TAGS;
    public boolean atTarget = false;

    public String targetName = "";
    public int tagsUsed = 0;            // how many of the target's tags were used
    public String tagIds = "";          // which ones, for telemetry
    public double distanceIn = Double.NaN;
    public double headingDeg = Double.NaN;
    public double wallAngleDeg = Double.NaN;   // NaN = assumed facing the target straight on

    /** True when at least one usable tag from the target is seen. */
    public boolean seesTarget() {
        return status == AlignStatus.ALIGNING || status == AlignStatus.AT_TARGET;
    }

    /** Converts to mecanum wheel powers: {frontLeft, frontRight, backLeft, backRight}. */
    public double[] toMotorPowers() {
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        return new double[] { fl / max, fr / max, bl / max, br / max };
    }
}
