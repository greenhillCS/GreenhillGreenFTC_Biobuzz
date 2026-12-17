package org.firstinspires.ftc.teamcode.everybot;

/**
 * One AprilTag that belongs to a target, and where it sits relative to the target's center.
 *
 * xOffsetIn: inches from the target's center to this tag, measured along the target,
 *            as seen when facing the target.
 *            Positive = tag is to the RIGHT of center, negative = LEFT of center.
 */
public class TargetTag {
    public final int id;
    public final double xOffsetIn;

    public TargetTag(int id, double xOffsetIn) {
        this.id = id;
        this.xOffsetIn = xOffsetIn;
    }
}
