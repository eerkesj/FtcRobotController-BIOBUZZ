package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

/**
 * Every field position the autos drive to.
 *
 * <p><b>All of these numbers are placeholders.</b> This team does not have verified
 * BIOBUZZ field coordinates. A value of {@code 0, 0} means "not measured yet."
 * The robot will not drive a leg whose x and y are still both 0, and it will not
 * drive at all until {@link #POSES_HAVE_BEEN_MEASURED} is true.
 *
 * <p>How to fill this in:
 * <ol>
 *   <li>Put the robot where that step should happen.</li>
 *   <li>Read x, y, and heading (degrees) off the driver station. Pedro's pose is
 *       the center of the robot, in inches. Heading 0 is the direction you called
 *       "forward" when you set the start pose.</li>
 *   <li>Type those three numbers over the zeros.</li>
 *   <li>When every leg you care about is filled, set {@link #POSES_HAVE_BEEN_MEASURED}
 *       to true and test at low speed.</li>
 * </ol>
 *
 * Do not copy a 0,0 pose into a match and do not type a coordinate you got from a
 * picture of someone else's field. The robot center will not sit on the field
 * origin, so 0,0 is reserved for "empty" and {@link #isFilled} treats it that way.
 *
 * <p>Red is the blue path mirrored across {@link #FIELD_CENTER_X_IN}. That mirror
 * stays off until you write a centerline you measured (or took from the official
 * field drawing). Pedro's own docs have used 70.75 and 72 for different field
 * sizes. Neither number is written here, because the BIOBUZZ arena drawing was
 * not available when this file was written.
 */
public final class FieldWaypoints {
    private FieldWaypoints() {}

    /** Master switch. Leave false until the poses below were measured on your field. */
    public static final boolean POSES_HAVE_BEEN_MEASURED = false;

    /**
     * When true, the red auto mirrors every pose below across {@link #FIELD_CENTER_X_IN}.
     * Red will refuse to drive while the centerline is still 0.
     */
    public static final boolean MIRROR_RED_FROM_BLUE = true;

    /** TODO(field): x of the field centerline, in inches. Required before the red auto will drive. */
    public static final double FIELD_CENTER_X_IN = 0.0;

    /** Second flower cycle. Leave false until the first flower and the other-side shot work. */
    public static final boolean COLLECT_SECOND_FLOWER = false;

    /**
     * TODO(tune): how long auto runs the intake at a flower, in seconds.
     * This is a timeout so the auto moves on, not a measured cycle time.
     * The intake also stops early if it already holds 4 balls.
     */
    public static final double FLOWER_INTAKE_SECONDS = 2.0;

    // Shot distances are horizontal inches for the RPM map. 0 means "do not shoot".
    // They are not field coordinates. Fill them from the same tape-measure test as ShotMap.
    public static final double PRELOAD_SHOT_DISTANCE_IN = 0.0;       // TODO(shot)
    public static final double OTHER_SIDE_SHOT_DISTANCE_IN = 0.0;    // TODO(shot)
    public static final double FLOWER_2_SHOT_DISTANCE_IN = 0.0;      // TODO(shot)

    // ---- poses: x inches, y inches, heading degrees. All zeros on purpose. ----

    public static final double START_X = 0.0;            // TODO(field)
    public static final double START_Y = 0.0;            // TODO(field)
    public static final double START_HEADING_DEG = 0.0;  // TODO(field)

    public static final double PRELOAD_SHOT_X = 0.0;            // TODO(field)
    public static final double PRELOAD_SHOT_Y = 0.0;            // TODO(field)
    public static final double PRELOAD_SHOT_HEADING_DEG = 0.0;  // TODO(field)

    public static final double FLOWER_1_X = 0.0;            // TODO(field)
    public static final double FLOWER_1_Y = 0.0;            // TODO(field)
    public static final double FLOWER_1_HEADING_DEG = 0.0;  // TODO(field)

    public static final double OTHER_SIDE_X = 0.0;            // TODO(field)
    public static final double OTHER_SIDE_Y = 0.0;            // TODO(field)
    public static final double OTHER_SIDE_HEADING_DEG = 0.0;  // TODO(field)

    public static final double FLOWER_2_X = 0.0;            // TODO(field)
    public static final double FLOWER_2_Y = 0.0;            // TODO(field)
    public static final double FLOWER_2_HEADING_DEG = 0.0;  // TODO(field)

    public static final double FLOWER_2_SHOT_X = 0.0;            // TODO(field)
    public static final double FLOWER_2_SHOT_Y = 0.0;            // TODO(field)
    public static final double FLOWER_2_SHOT_HEADING_DEG = 0.0;  // TODO(field)

    public static final double TIP_1_X = 0.0;            // TODO(field)
    public static final double TIP_1_Y = 0.0;            // TODO(field)
    public static final double TIP_1_HEADING_DEG = 0.0;  // TODO(field)

    public static final double TIP_2_X = 0.0;            // TODO(field)
    public static final double TIP_2_Y = 0.0;            // TODO(field)
    public static final double TIP_2_HEADING_DEG = 0.0;  // TODO(field)

    public static final double TIP_3_X = 0.0;            // TODO(field)
    public static final double TIP_3_Y = 0.0;            // TODO(field)
    public static final double TIP_3_HEADING_DEG = 0.0;  // TODO(field)

    public static final double PARK_X = 0.0;            // TODO(field)
    public static final double PARK_Y = 0.0;            // TODO(field)
    public static final double PARK_HEADING_DEG = 0.0;  // TODO(field)

    /** A pose still at the origin is an unfilled placeholder, not a real starting spot. */
    public static boolean isFilled(double x, double y) {
        return x != 0.0 || y != 0.0;
    }

    /**
     * @return a sentence the auto should show, or null when this alliance is allowed to drive.
     */
    public static String blockedReason(Alliance alliance) {
        if (!POSES_HAVE_BEEN_MEASURED) {
            return "FieldWaypoints.POSES_HAVE_BEEN_MEASURED is false, so this auto will not drive. "
                    + "Measure the poses, write them over the zeros, then set the flag.";
        }
        if (alliance == Alliance.RED && MIRROR_RED_FROM_BLUE && FIELD_CENTER_X_IN == 0.0) {
            return "Red mirrors blue, and FIELD_CENTER_X_IN is still 0. "
                    + "Write the measured field centerline before running the red auto.";
        }
        return null;
    }

    public static Pose start(Alliance alliance) {
        return pose(alliance, START_X, START_Y, START_HEADING_DEG);
    }

    public static Pose preloadShot(Alliance alliance) {
        return pose(alliance, PRELOAD_SHOT_X, PRELOAD_SHOT_Y, PRELOAD_SHOT_HEADING_DEG);
    }

    public static Pose flower1(Alliance alliance) {
        return pose(alliance, FLOWER_1_X, FLOWER_1_Y, FLOWER_1_HEADING_DEG);
    }

    public static Pose otherSide(Alliance alliance) {
        return pose(alliance, OTHER_SIDE_X, OTHER_SIDE_Y, OTHER_SIDE_HEADING_DEG);
    }

    public static Pose flower2(Alliance alliance) {
        return pose(alliance, FLOWER_2_X, FLOWER_2_Y, FLOWER_2_HEADING_DEG);
    }

    public static Pose flower2Shot(Alliance alliance) {
        return pose(alliance, FLOWER_2_SHOT_X, FLOWER_2_SHOT_Y, FLOWER_2_SHOT_HEADING_DEG);
    }

    public static Pose tip1(Alliance alliance) {
        return pose(alliance, TIP_1_X, TIP_1_Y, TIP_1_HEADING_DEG);
    }

    public static Pose tip2(Alliance alliance) {
        return pose(alliance, TIP_2_X, TIP_2_Y, TIP_2_HEADING_DEG);
    }

    public static Pose tip3(Alliance alliance) {
        return pose(alliance, TIP_3_X, TIP_3_Y, TIP_3_HEADING_DEG);
    }

    public static Pose park(Alliance alliance) {
        return pose(alliance, PARK_X, PARK_Y, PARK_HEADING_DEG);
    }

    private static Pose pose(Alliance alliance, double x, double y, double headingDeg) {
        PoseFactory factory = PoseFactory.degrees();
        if (alliance == Alliance.RED && MIRROR_RED_FROM_BLUE) {
            factory = factory.mirrorX(FIELD_CENTER_X_IN);
        }
        return factory.of(x, y, headingDeg);
    }
}
