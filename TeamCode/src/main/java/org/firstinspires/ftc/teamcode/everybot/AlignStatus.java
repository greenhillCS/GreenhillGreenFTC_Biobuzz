package org.firstinspires.ftc.teamcode.everybot;

/** Why the aligner is (or isn't) driving. */
public enum AlignStatus {
    NO_TAGS,          // camera sees no AprilTags at all
    NO_TARGET_TAGS,   // sees tags, but none belong to the selected target
    NO_3D_DATA,       // target tags seen but no 3D pose (turn on 3D in the pipeline)
    UPSIDE_DOWN,      // target tags seen but all upside down (only if REQUIRE_UPRIGHT)
    ALIGNING,         // target seen, not lined up yet
    AT_TARGET         // within distance and heading tolerance - ready to shoot
}
