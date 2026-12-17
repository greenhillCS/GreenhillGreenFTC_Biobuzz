package org.firstinspires.ftc.teamcode.everybot;

/**
 * >>> EDIT THIS FILE <<<
 * The four target setups. Each one lists its AprilTags and each tag's offset
 * (inches) from the target's center: + = right of center, - = left of center,
 * as seen when facing the target.
 *
 * new AlignTarget(name, distance inches, heading degrees, tags...)
 */
public final class FieldTargets {

    public static final AlignTarget BLUE_LEFT = new AlignTarget("Blue Left", 35, 0,
            new TargetTag(38, -18.0),     // <-- set tag ids and offsets
            new TargetTag(39,  -6.0),
            new TargetTag(40,   6.0),
            new TargetTag(41,  18.0));

    public static final AlignTarget BLUE_RIGHT = new AlignTarget("Blue Right", 35, 0,
            new TargetTag(42, -18.0),
            new TargetTag(43,  -6.0),
            new TargetTag(44,   6.0),
            new TargetTag(45,  18.0));

    public static final AlignTarget RED_LEFT = new AlignTarget("Red Left", 35, 0,
            new TargetTag(30,  -18.0),
            new TargetTag(31,  -6.0),
            new TargetTag(32,   6.0),
            new TargetTag(33,  18.0));

    public static final AlignTarget RED_RIGHT = new AlignTarget("Red Right", 35, 0,
            new TargetTag(34, -18.0),
            new TargetTag(35,  -6.0),
            new TargetTag(36,   6.0),
            new TargetTag(37,  18.0));

    private FieldTargets() {}
}
