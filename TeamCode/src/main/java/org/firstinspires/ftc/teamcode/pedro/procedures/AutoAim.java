package org.firstinspires.ftc.teamcode.pedro.procedures;

/**
 * Pure field geometry for autonomous shooting: which HIVE to aim at, how far away it is, and
 * which turret angle points the shooter at it. Angles are radians in, degrees out; field
 * coordinates are Pedro inches with (0,0) at the field corner.
 */
public final class AutoAim {
    private AutoAim() { }

    public enum Alliance {
        RED(new int[] {30, 31, 32, 33, 34, 35, 36, 37}),
        BLUE(new int[] {38, 39, 40, 41, 42, 43, 44, 45});

        /** Both BIOBUZZ clusters (scoring and audience) belonging to this alliance. */
        public final int[] hiveTagIds;

        Alliance(int[] hiveTagIds) { this.hiveTagIds = hiveTagIds; }
    }

    /** HIVE centers, matching DualShooterTestTeleOp: field center X, 18.57 in from each edge. */
    public static final double HIVE_X = 72.0;
    public static final double HIVE_INSET_FROM_EDGE = 18.571914;
    public static final double[][] HIVES = {
            {HIVE_X, HIVE_INSET_FROM_EDGE},
            {HIVE_X, 144.0 - HIVE_INSET_FROM_EDGE},
    };

    /** Shooter exit sits this far from robot center, opposite the intake (Pedro heading) side. */
    public static final double SHOOTER_OFFSET_INCHES = 3.6;

    /** Returns {x, y} of the shooter exit for a robot center pose. */
    public static double[] shooterPoint(double x, double y, double heading) {
        return new double[] {
                x - SHOOTER_OFFSET_INCHES * Math.cos(heading),
                y - SHOOTER_OFFSET_INCHES * Math.sin(heading)};
    }

    /** Returns the HIVE closest to the given point. */
    public static double[] nearestHive(double x, double y) {
        double[] best = HIVES[0];
        for (double[] hive : HIVES) {
            if (Math.hypot(hive[0] - x, hive[1] - y) < Math.hypot(best[0] - x, best[1] - y)) {
                best = hive;
            }
        }
        return best;
    }

    /** Horizontal distance from the shooter exit to the nearest HIVE. */
    public static double distanceToHive(double x, double y, double heading) {
        double[] shooter = shooterPoint(x, y, heading);
        double[] hive = nearestHive(shooter[0], shooter[1]);
        return Math.hypot(hive[0] - shooter[0], hive[1] - shooter[1]);
    }

    /**
     * Turret angle (degrees, counter-clockwise positive, relative to the turret's zero) that
     * points the shooter at the nearest HIVE, clamped to +/- limitDeg so the turret never
     * winds through its cable.
     *
     * @param zeroOffsetDeg direction the shooter faces at turret zero, relative to robot heading
     */
    public static double turretTargetDeg(double x, double y, double heading,
                                         double zeroOffsetDeg, double limitDeg) {
        double[] shooter = shooterPoint(x, y, heading);
        double[] hive = nearestHive(shooter[0], shooter[1]);
        double fieldDeg = Math.toDegrees(Math.atan2(hive[1] - shooter[1], hive[0] - shooter[0]));
        double relative = wrapDeg(fieldDeg - Math.toDegrees(heading) - zeroOffsetDeg);
        double limit = Math.abs(limitDeg);
        return Math.max(-limit, Math.min(limit, relative));
    }

    /** Wraps an angle into (-180, 180]. */
    public static double wrapDeg(double deg) {
        double wrapped = deg % 360.0;
        if (wrapped <= -180.0) wrapped += 360.0;
        if (wrapped > 180.0) wrapped -= 360.0;
        return wrapped;
    }
}
