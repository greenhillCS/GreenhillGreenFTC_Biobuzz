package org.firstinspires.ftc.teamcode.everybot;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.List;

/**
 * Camera-only alignment on a target made of several AprilTags.
 *
 * Each loop, for every visible tag that belongs to the target:
 *   1. find where the tag is (from the camera's angle and 3D distance to it)
 *   2. shift that point by the tag's xOffset to get where the target's CENTER is
 *   3. work out the heading and distance from the camera to that center
 * Then the headings and distances from all visible tags are averaged.
 *
 * One tag is enough. With two or more, the code also measures which way the
 * target is angled, so the offsets are applied along the target itself.
 */
public class AprilTagAutoAlign {

    // ------------------------------------------------------------------
    // CONFIGURATION
    // ------------------------------------------------------------------
    // Shown in telemetry so you can confirm the robot is running THIS file.
    public static final String VERSION = "everybot-v5";

    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 0;    // AprilTag pipeline with full 3D enabled

    // true = camera on the BACK of the robot (driving forward moves AWAY from the target)
    public static boolean CAMERA_FACES_BACKWARD = false;

    // Smoothing: 1.0 = none, smaller = smoother but slower to react
    public static double HEADING_FILTER  = 0.3;
    public static double DISTANCE_FILTER = 0.5;

    // With 2+ tags seen, measure the target's angle so offsets go along the target.
    // With only 1 tag, the target is assumed to face the camera straight on.
    public static boolean USE_WALL_ANGLE_ESTIMATE = true;
    public static double MIN_TAG_SPAN_IN    = 8.0;   // tags closer than this are too noisy to measure angle
    public static double MAX_WALL_ANGLE_DEG = 60.0;  // ignore angle readings bigger than this

    // ---- Upright check ----
    public enum OrientationSource { CORNERS, POSE_ROLL }
    public static OrientationSource ORIENTATION_SOURCE = OrientationSource.POSE_ROLL;
    public static boolean REQUIRE_UPRIGHT = false;      // true = ignore tags that are upside down
    public static double UPRIGHT_REFERENCE_DEG = 0.0;   // rotation reading of an upright tag (calibrate)
    public static double UPRIGHT_TOLERANCE_DEG = 60.0;

    // Proportional gains
    public static double KP_FORWARD = 0.02;    // power per inch of distance error
    public static double KP_TURN    = 0.015;   // power per degree of heading error

    // Speed limits
    public static double MAX_FORWARD = 0.5;
    public static double MAX_TURN    = 0.4;

    // "Ready to shoot" tolerances
    public static double DISTANCE_TOL_IN = 3.0;
    public static double HEADING_TOL_DEG = 3.0;

    // ------------------------------------------------------------------
    // State
    // ------------------------------------------------------------------
    private final Limelight3A limelight;
    private boolean running = false;
    private double filteredHeadingDeg = Double.NaN;
    private double filteredDistanceIn = Double.NaN;
    private AlignTarget lastTarget = null;

    /** A target tag the camera can see this loop. */
    private static class SeenTag {
        final TargetTag tag;
        final double x, z;   // inches: x = right of camera, z = out from camera
        SeenTag(TargetTag tag, double x, double z) { this.tag = tag; this.x = x; this.z = z; }
    }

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

    /** Clears the smoothing. Happens automatically when the target changes. */
    public void reset() {
        filteredHeadingDeg = Double.NaN;
        filteredDistanceIn = Double.NaN;
    }

    /** Call every loop. Returns drive instructions and a status for the given target. */
    public DriveCommand update(AlignTarget target) {
        start();
        if (target != lastTarget) {
            reset();
            lastTarget = target;
        }

        DriveCommand cmd = new DriveCommand();
        cmd.targetName = target.name;

        LLResult result = limelight.getLatestResult();
        List<LLResultTypes.FiducialResult> fiducials =
                (result != null && result.isValid()) ? result.getFiducialResults() : null;
        if (fiducials == null || fiducials.isEmpty()) {
            reset();
            cmd.status = AlignStatus.NO_TAGS;
            return cmd;
        }

        // ---- Collect the target's tags that are usable this loop ----
        List<SeenTag> seen = new ArrayList<>();
        boolean sawUpsideDown = false, sawNo3d = false;
        StringBuilder ids = new StringBuilder();

        for (LLResultTypes.FiducialResult f : fiducials) {
            TargetTag tt = target.find(f.getFiducialId());
            if (tt == null) continue;                        // not part of this target

            if (REQUIRE_UPRIGHT && !isUpright(tagRotationDeg(f))) {
                sawUpsideDown = true;
                continue;
            }
            double range = rangeInches(f.getTargetPoseCameraSpace());
            if (Double.isNaN(range)) {
                sawNo3d = true;
                continue;
            }

            double[] p = floorPoint(range, f.getTargetXDegrees(), f.getTargetYDegrees());
            seen.add(new SeenTag(tt, p[0], p[1]));
            if (ids.length() > 0) ids.append(",");
            ids.append(tt.id);
        }

        cmd.tagsUsed = seen.size();
        cmd.tagIds = ids.toString();
        if (seen.isEmpty()) {
            reset();
            cmd.status = sawUpsideDown ? AlignStatus.UPSIDE_DOWN
                       : sawNo3d       ? AlignStatus.NO_3D_DATA
                       :                 AlignStatus.NO_TARGET_TAGS;
            return cmd;
        }

        // ---- Which way does the target run? (unit vector toward the target's RIGHT) ----
        double wx = 1.0, wz = 0.0;   // default: target faces the camera straight on
        if (USE_WALL_ANGLE_ESTIMATE && seen.size() >= 2) {
            SeenTag left = seen.get(0), right = seen.get(0);
            for (SeenTag s : seen) {
                if (s.tag.xOffsetIn < left.tag.xOffsetIn)  left = s;
                if (s.tag.xOffsetIn > right.tag.xOffsetIn) right = s;
            }
            double span = right.tag.xOffsetIn - left.tag.xOffsetIn;
            if (span >= MIN_TAG_SPAN_IN) {
                double ex = right.x - left.x;
                double ez = right.z - left.z;
                double len = Math.hypot(ex, ez);
                if (len > 1e-6) {
                    ex /= len;
                    ez /= len;
                    double angle = Math.toDegrees(Math.atan2(ez, ex));
                    if (Math.abs(angle) <= MAX_WALL_ANGLE_DEG) {
                        wx = ex;
                        wz = ez;
                        cmd.wallAngleDeg = angle;
                    }
                }
            }
        }

        // ---- Heading and distance to the target's center, from each tag, averaged ----
        double headingSum = 0, distanceSum = 0;
        for (SeenTag s : seen) {
            double cx = s.x - s.tag.xOffsetIn * wx;   // target center, as estimated from this tag
            double cz = s.z - s.tag.xOffsetIn * wz;
            headingSum  += Math.toDegrees(Math.atan2(cx, cz));   // + = center is to the right
            distanceSum += Math.hypot(cx, cz);
        }
        double rawHeading  = headingSum  / seen.size();
        double rawDistance = distanceSum / seen.size();

        filteredHeadingDeg = Double.isNaN(filteredHeadingDeg) ? rawHeading
                : filteredHeadingDeg + HEADING_FILTER * (rawHeading - filteredHeadingDeg);
        filteredDistanceIn = Double.isNaN(filteredDistanceIn) ? rawDistance
                : filteredDistanceIn + DISTANCE_FILTER * (rawDistance - filteredDistanceIn);

        // Center appearing to the right = robot rotated CCW of it, so heading is CCW positive
        cmd.headingDeg = filteredHeadingDeg;
        cmd.distanceIn = filteredDistanceIn;

        // ---- Control ----
        double distanceError = cmd.distanceIn - target.distanceIn;           // + = too far
        double headingError  = wrapDeg(cmd.headingDeg - target.headingDeg);  // + = rotated CCW

        boolean atDistance = Math.abs(distanceError) <= DISTANCE_TOL_IN;
        boolean atHeading  = Math.abs(headingError)  <= HEADING_TOL_DEG;

        // Too far -> move toward the target. With a rear camera that means driving backward.
        double towardTarget = CAMERA_FACES_BACKWARD ? -1.0 : 1.0;
        cmd.forward = atDistance ? 0
                : Range.clip(towardTarget * distanceError * KP_FORWARD, -MAX_FORWARD, MAX_FORWARD);
        cmd.turn = atHeading ? 0
                : Range.clip(headingError * KP_TURN, -MAX_TURN, MAX_TURN);
        cmd.strafe = 0;

        cmd.atTarget = atDistance && atHeading;
        cmd.status = cmd.atTarget ? AlignStatus.AT_TARGET : AlignStatus.ALIGNING;
        return cmd;
    }

    // ------------------------------------------------------------------
    // Helpers
    // ------------------------------------------------------------------

    /** How far the tag is rotated (for the upright check). NaN if no data. */
    private static double tagRotationDeg(LLResultTypes.FiducialResult tag) {
        if (ORIENTATION_SOURCE == OrientationSource.CORNERS) {
            List<List<Double>> c = tag.getTargetCorners();
            if (c == null || c.size() < 2 || c.get(0).size() < 2 || c.get(1).size() < 2) {
                return Double.NaN;
            }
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

    /** Straight-line distance from camera to tag, in inches. NaN if no 3D data. */
    private static double rangeInches(Pose3D pose) {
        if (pose == null) return Double.NaN;
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        double r = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        return r > 0.001 ? r : Double.NaN;
    }

    /** Tag position on the floor plane: {x inches right, z inches out from camera}. */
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
