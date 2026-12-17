package org.firstinspires.ftc.teamcode.everybot;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * A target to line up on: a group of AprilTags, each with its offset from the target's center,
 * plus the distance and heading the robot should end up at.
 */
public class AlignTarget {
    public final String name;
    public final double distanceIn;   // desired distance from camera to the target's center
    public final double headingDeg;   // 0 = pointing at the target's center (CCW positive)
    public final List<TargetTag> tags;

    public AlignTarget(String name, double distanceIn, double headingDeg, TargetTag... tags) {
        this.name = name;
        this.distanceIn = distanceIn;
        this.headingDeg = headingDeg;
        this.tags = Collections.unmodifiableList(Arrays.asList(tags));
    }

    /** Returns the TargetTag with this id, or null if this target doesn't use it. */
    public TargetTag find(int id) {
        for (TargetTag t : tags) {
            if (t.id == id) return t;
        }
        return null;
    }
}
