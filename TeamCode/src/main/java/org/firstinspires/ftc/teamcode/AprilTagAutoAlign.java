package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/**
 * Camera-only fine alignment for a mecanum robot, using a Limelight and two AprilTags.
 * Designed to take over after Pedro Pathing (or a driver) gets the robot close.
 *
 * The TeleOp chooses which two tags to use by passing an AlignTarget to update().
 * If BOTH tags are visible AND upright, update() returns a DriveCommand that:
 *   - turns the robot until it faces the two tags squarely (heading)
 *   - drives until the robot is the target distance from the tags (forward)
 * Strafe is always 0, so the driver can still slide left/right freely.
 * Otherwise it returns a zero command and a Status saying why.
 *
 * DriveCommand conventions (robot-centric, range -1..1):
 *   forward  + = drive forward
 *   strafe   + = strafe right   (always 0 from this class)
 *   turn     + = rotate clockwise
 * NOTE: Pedro Pathing's setTeleOpDrive uses strafe + = LEFT and turn + = COUNTERCLOCKWISE,
 *       so pass (forward, -strafe, -turn) to Pedro.
 */
public class AprilTagAutoAlign {

    // ------------------------------------------------------------------
    // CONFIGURATION
    // ------------------------------------------------------------------
    public static String LIMELIGHT_NAME = "limelight";   // name in your robot config
    public static int PIPELINE = 0;    // AprilTag pipeline with full 3D enabled

    // true  = camera is on the BACK of the robot, facing backward
    //         (driving forward moves AWAY from the tags)
    // false = camera is on the front, facing forward
    public static boolean CAMERA_FACES_BACKWARD = true;

    public static double DEFAULT_DISTANCE_IN = 200.0;  // used when an AlignTarget doesn't give one
    public static double DEFAULT_HEADING_DEG = 0.0;    // 0 = square to the tags (CCW positive)

    // true  = distance measured straight out from the line between the tags
    //         (stays the same as you strafe along them - recommended)
    // false = average straight-line distance to the two tags
    public static boolean USE_PERPENDICULAR_DISTANCE = true;

    // Heading from the camera is noisy at long range; this smooths it.
    // 1.0 = no smoothing, smaller = smoother but slower to react.
    public static double HEADING_FILTER = 0.3;

    // ---- Upright / upside-down check ----
    public enum OrientationSource {
        CORNERS,    // uses the tag's corner points in the image (most direct)
        POSE_ROLL   // uses the roll angle of the tag's 3D pose
    }
    public static OrientationSource ORIENTATION_SOURCE = OrientationSource.CORNERS;
    public static boolean REQUIRE_UPRIGHT = true;          // refuse to drive if a tag is upside down
    public static double UPRIGHT_REFERENCE_DEG = 0.0;      // rotation reading of an UPRIGHT tag (calibrate!)
    public static double UPRIGHT_TOLERANCE_DEG = 60.0;     // how far from the reference still counts as upright

    // Proportional gains (start small and tune up)
    public static double KP_FORWARD = 0.02;   // power per inch of distance error
    public static double KP_TURN    = 0.015;  // power per degree of heading error

    // Speed limits
    public static double MAX_FORWARD = 0.5;
    public static double MAX_TURN    = 0.4;

    // "Close enough" tolerances
    public static double DISTANCE_TOL_IN = 2.0;
    public static double HEADING_TOL_DEG = 2.0;

    // ------------------------------------------------------------------
    // Which two tags to line up on (created by the TeleOp)
    // ------------------------------------------------------------------
    public static class AlignTarget {
        public final int tagAId, tagBId;
        public final double distanceIn;
        public final double headingDeg;

        public AlignTarget(int tagAId, int tagBId) {
            this(tagAId, tagBId, DEFAULT_DISTANCE_IN, DEFAULT_HEADING_DEG);
        }

        public AlignTarget(int tagAId, int tagBId, double distanceIn, double headingDeg) {
            this.tagAId = tagAId;
            this.tagBId = tagBId;
            this.distanceIn = distanceIn;
            this.headingDeg = headingDeg;
        }

        boolean sameAs(AlignTarget o) {
            return o != null && o.tagAId == tagAId && o.tagBId == tagBId;
        }
    }

    // ------------------------------------------------------------------
    // Output
    // ------------------------------------------------------------------
    public enum Status {
        NO_TAGS,            // no AprilTags at all
        MISSING_TAG,        // only one (or neither) of the two requested tags
        NO_3D_DATA,         // tags seen but no 3D pose (turn on 3D in the pipeline)
        NO_ORIENTATION,     // couldn't tell if the tags are upright
        UPSIDE_DOWN,        // at least one tag is upside down
        ALIGNING,           // driving toward the target
        AT_TARGET           // heading and distance within tolerance
    }

    public static class DriveCommand {
        public double forward = 0, strafe = 0, turn = 0;
        public Status status = Status.NO_TAGS;
        public boolean tagsVisible = false;   // both requested tags seen
        public boolean atTarget = false;
        public boolean tagAUpright = false, tagBUpright = false;
        public double tagARotationDeg = Double.NaN, tagBRotationDeg = Double.NaN;  // for calibration
        public double distanceIn = Double.NaN, headingDeg = Double.NaN, txDeg = Double.NaN;

        /** True when the robot is being driven by this class (tags good). */
        public boolean isDriving() {
            return status == Status.ALIGNING || status == Status.AT_TARGET;
        }

        /**
         * Converts to mecanum wheel powers (for TeleOps that don't use Pedro).
         * @return {frontLeft, frontRight, backLeft, backRight}
         */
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

    // ------------------------------------------------------------------
    // Hardware / state
    // ------------------------------------------------------------------
    private final Limelight3A limelight;
    private boolean running = false;
    private double filteredHeadingDeg = Double.NaN;
    private AlignTarget lastTarget = null;

    public AprilTagAutoAlign(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
    }

    public void start() {
        if (!running) {
            limelight.start();
            running = true;
        }
    }

    public void stop() {
        if (running) {
            limelight.stop();
            running = false;
        }
    }

    /** Clears the heading smoothing. Call when starting a new alignment. */
    public void reset() {
        filteredHeadingDeg = Double.NaN;
    }

    /** Convenience: line up on two tags using the default distance and heading. */
    public DriveCommand update(int tagAId, int tagBId) {
        return update(new AlignTarget(tagAId, tagBId));
    }

    /**
     * Call every loop while aligning. Returns drive instructions and a status.
     */
    public DriveCommand update(AlignTarget target) {
        start();
        if (!target.sameAs(lastTarget)) {
            reset();
            lastTarget = target;
        }

        DriveCommand cmd = new DriveCommand();

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            reset();
            cmd.status = Status.NO_TAGS;
            return cmd;
        }

        LLResultTypes.FiducialResult tagA = null, tagB = null;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags != null) {
            for (LLResultTypes.FiducialResult t : tags) {
                if (t.getFiducialId() == target.tagAId) tagA = t;
                if (t.getFiducialId() == target.tagBId) tagB = t;
            }
        }
        if (tagA == null || tagB == null) {
            reset();
            cmd.status = Status.MISSING_TAG;
            return cmd;
        }
        cmd.tagsVisible = true;

        // ---- Upright check ----
        cmd.tagARotationDeg = tagRotationDeg(tagA);
        cmd.tagBRotationDeg = tagRotationDeg(tagB);
        cmd.tagAUpright = isUpright(cmd.tagARotationDeg);
        cmd.tagBUpright = isUpright(cmd.tagBRotationDeg);
        if (REQUIRE_UPRIGHT) {
            if (Double.isNaN(cmd.tagARotationDeg) || Double.isNaN(cmd.tagBRotationDeg)) {
                reset();
                cmd.status = Status.NO_ORIENTATION;
                return cmd;
            }
            if (!cmd.tagAUpright || !cmd.tagBUpright) {
                reset();
                cmd.status = Status.UPSIDE_DOWN;
                return cmd;
            }
        }

        // ---- 3D ranges ----
        double rangeA = rangeInches(tagA.getTargetPoseCameraSpace());
        double rangeB = rangeInches(tagB.getTargetPoseCameraSpace());
        if (Double.isNaN(rangeA) || Double.isNaN(rangeB)) {
            reset();
            cmd.status = Status.NO_3D_DATA;
            return cmd;
        }

        // ---- Heading from the line between the tags ----
        double[] a = floorPoint(rangeA, tagA.getTargetXDegrees(), tagA.getTargetYDegrees());
        double[] b = floorPoint(rangeB, tagB.getTargetXDegrees(), tagB.getTargetYDegrees());
        double dx = b[0] - a[0];
        double dz = b[1] - a[1];
        if (dx < 0) { dx = -dx; dz = -dz; }   // works no matter which tag is on the left

        double rawHeadingDeg = -Math.toDegrees(Math.atan2(dz, dx));  // CCW positive
        if (Double.isNaN(filteredHeadingDeg)) {
            filteredHeadingDeg = rawHeadingDeg;
        } else {
            filteredHeadingDeg += HEADING_FILTER * (rawHeadingDeg - filteredHeadingDeg);
        }
        cmd.headingDeg = filteredHeadingDeg;

        // ---- Distance ----
        double lineLength = Math.hypot(dx, dz);
        if (USE_PERPENDICULAR_DISTANCE && lineLength > 0.5) {
            cmd.distanceIn = Math.abs(a[0] * b[1] - a[1] * b[0]) / lineLength;
        } else {
            cmd.distanceIn = (rangeA + rangeB) / 2.0;
        }
        cmd.txDeg = (tagA.getTargetXDegrees() + tagB.getTargetXDegrees()) / 2.0;

        // ---- Control ----
        double distanceError = cmd.distanceIn - target.distanceIn;          // + = too far from tags
        double headingError  = wrapDeg(cmd.headingDeg - target.headingDeg); // + = rotated CCW

        boolean atDistance = Math.abs(distanceError) < DISTANCE_TOL_IN;
        boolean atHeading  = Math.abs(headingError)  < HEADING_TOL_DEG;

        // Too far -> move toward the tags. With a rear camera that means driving backward.
        double towardTags = CAMERA_FACES_BACKWARD ? -1.0 : 1.0;
        cmd.forward = atDistance ? 0
                : Range.clip(towardTags * distanceError * KP_FORWARD, -MAX_FORWARD, MAX_FORWARD);
        // Turning is the same either way: the camera rotates with the robot.
        cmd.turn    = atHeading  ? 0 : Range.clip(headingError  * KP_TURN,    -MAX_TURN,    MAX_TURN);
        cmd.strafe  = 0;
        cmd.atTarget = atDistance && atHeading;
        cmd.status = cmd.atTarget ? Status.AT_TARGET : Status.ALIGNING;
        return cmd;
    }

    // ------------------------------------------------------------------
    // Helpers
    // ------------------------------------------------------------------

    /**
     * How far the tag is rotated in the camera image, in degrees.
     * An upright tag reads close to UPRIGHT_REFERENCE_DEG; an upside-down tag
     * reads about 180 degrees away from it. Returns NaN if no data.
     */
    private static double tagRotationDeg(LLResultTypes.FiducialResult tag) {
        if (ORIENTATION_SOURCE == OrientationSource.CORNERS) {
            List<List<Double>> c = tag.getTargetCorners();
            if (c == null || c.size() < 2 || c.get(0).size() < 2 || c.get(1).size() < 2) {
                return Double.NaN;
            }
            // Corner order is fixed to the tag itself, so this edge spins with the tag
            double ex = c.get(1).get(0) - c.get(0).get(0);
            double ey = c.get(1).get(1) - c.get(0).get(1);
            if (Math.hypot(ex, ey) < 1e-6) return Double.NaN;
            return Math.toDegrees(Math.atan2(ey, ex));
        } else {
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) return Double.NaN;
            return pose.getOrientation().getRoll(AngleUnit.DEGREES);
        }
    }

    private static boolean isUpright(double rotationDeg) {
        if (Double.isNaN(rotationDeg)) return false;
        return Math.abs(wrapDeg(rotationDeg - UPRIGHT_REFERENCE_DEG)) <= UPRIGHT_TOLERANCE_DEG;
    }

    /** Straight-line distance from camera to tag, in inches. */
    private static double rangeInches(Pose3D pose) {
        if (pose == null) return Double.NaN;
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        double r = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        return r > 0.001 ? r : Double.NaN;
    }

    /** Tag position on the floor plane: {x inches right, z inches forward}. */
    private static double[] floorPoint(double rangeIn, double txDeg, double tyDeg) {
        double horizontal = rangeIn * Math.cos(Math.toRadians(tyDeg));
        double tx = Math.toRadians(txDeg);
        return new double[] { horizontal * Math.sin(tx), horizontal * Math.cos(tx) };
    }

    private static double wrapDeg(double deg) {
        while (deg > 180)  deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }
}