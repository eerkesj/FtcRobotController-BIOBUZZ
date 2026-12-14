package org.firstinspires.ftc.teamcode.util;

/**
 * Distance (inches) to exit-lip servo position and flywheel RPM.
 *
 * <p>The table below is the design doc's UNTUNED starting guess (drag-free
 * ballistics, then a rough slip factor). It is not a map from the shooting test.
 * Replace both arrays after you tape distances on the real hive and record the
 * lowest RPM that makes the shot. The distance knots are table entries, not
 * field waypoints.
 *
 * <p>Lip positions are servo units from 0.0 to 1.0 and were placeholders in the
 * design note ("set on the robot"). A nectar map is intentionally absent: the
 * shooter is pollen-first until a nectar gap is proven.
 */
public final class ShotMap {
    public static final class Shot {
        public final double lipPosition;
        public final double rpm;

        public Shot(double lipPosition, double rpm) {
            this.lipPosition = lipPosition;
            this.rpm = rpm;
        }
    }

    private final double[] distanceIn;
    private final double[] lipPosition;
    private final double[] rpm;

    public ShotMap(double[] distanceIn, double[] lipPosition, double[] rpm) {
        if (distanceIn.length != lipPosition.length || distanceIn.length != rpm.length) {
            throw new IllegalArgumentException("Shot map columns must be the same length");
        }
        this.distanceIn = distanceIn;
        this.lipPosition = lipPosition;
        this.rpm = rpm;
    }

    /** Linear interpolation. Distances outside the table clamp to the nearest end. */
    public Shot lookup(double distanceInches) {
        if (distanceIn.length == 0) {
            return new Shot(0.0, 0.0);
        }
        if (distanceInches <= distanceIn[0]) {
            return new Shot(lipPosition[0], rpm[0]);
        }
        for (int i = 1; i < distanceIn.length; i++) {
            if (distanceInches <= distanceIn[i]) {
                double span = distanceIn[i] - distanceIn[i - 1];
                double t = span == 0.0 ? 0.0 : (distanceInches - distanceIn[i - 1]) / span;
                return new Shot(
                        lipPosition[i - 1] + t * (lipPosition[i] - lipPosition[i - 1]),
                        rpm[i - 1] + t * (rpm[i] - rpm[i - 1]));
            }
        }
        int last = distanceIn.length - 1;
        return new Shot(lipPosition[last], rpm[last]);
    }

    public static final ShotMap POLLEN = new ShotMap(
            new double[]{54, 72, 96, 120},
            new double[]{0.90, 0.80, 0.65, 0.55},
            new double[]{3400, 3700, 4100, 4500});
}
